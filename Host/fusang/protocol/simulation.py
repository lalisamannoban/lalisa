"""Dual-board firmware model injected into the simulated CAN transport."""
from collections import defaultdict, deque
from dataclasses import dataclass, field
from functools import wraps
from math import isfinite
from threading import RLock

from ..transport.backend import CanFrame
from . import codes as c, frames, rpc
from .codes import BoardState as State, Channel, Command as C, GripParam as GP, MotionParam as MP
from .rpc import Result as R
from .validation import GRIP_RANGES, motion_param_valid, validate_request


def synchronized(method):
    @wraps(method)
    def invoke(self, *args, **kwargs):
        with self._lock:
            return method(self, *args, **kwargs)
    return invoke


@dataclass
class _Record:
    sequence: int
    request: bytes
    response: bytes = b""
    active: bool = False
    drops: int = 0


@dataclass
class _Session:
    board: int
    generation: int = 0
    nonce: int = 0
    newest: int = 0
    last_contact: float = 0
    released: int = 0
    expired: bool = False
    records: list = field(default_factory=lambda: [None] * rpc.CACHE_SIZE)
    cursor: int = 0
    latched: int = State.READY
    fault: int = 0

    def allocate(self, sequence, payload):
        while self.records[self.cursor] is not None and self.records[self.cursor].active:
            self.cursor = (self.cursor + 1) % rpc.CACHE_SIZE
        record = _Record(sequence, payload)
        self.records[self.cursor] = record
        self.cursor = (self.cursor + 1) % rpc.CACHE_SIZE
        self.newest = sequence
        return record


@dataclass
class _Injection:
    result: int = R.OK
    delay_s: float = None
    timeout: bool = False
    drop_replies: int = 0
    stall: bool = False


@dataclass
class _Pending:
    session: _Session
    record: _Record
    due: float
    operation: object
    result: R = R.OK


def _truncated(numerator, denominator):
    magnitude = abs(numerator) // denominator
    return -magnitude if numerator < 0 else magnitude


class SimulatedBoards:
    def __init__(self, config, *, motion_s=0.04, pose=None, initial_state=State.READY):
        if not isfinite(motion_s) or motion_s < 0:
            raise ValueError("仿真动作时间必须为非负有限值")
        self.config = config
        self.motion_s = motion_s
        self._lock = RLock()
        self._boards = {board: _Session(board, latched=initial_state,
                                       fault=R.DRIVE_ERROR if initial_state == State.FAULT else 0)
                        for board in (c.BOARD_MASTER, c.BOARD_SLAVE)}
        self._active = {}
        self._injections = defaultdict(deque)
        self.axis_units = [0] * 3
        self.switch_units = [0] * 3
        self.enabled = [True] * 3
        self.axis_faults = 0
        self.homed = 0
        self.switches = 0
        self.slave_online = True
        self._peer_loss_pending = False
        self.grip_position = 2000  # centi-mm
        self.grip_angle = self.clamp_state = self.rotation_state = 0
        self.leds = [(0, 0, 0)] * c.LED_COUNT
        self.grip_params = dict(zip(GP, (100, 300, 360, 1200, 1, 50, 0, 0, 0, 1)))
        self._saved_grip = dict(self.grip_params)
        if initial_state in (State.STOPPED, State.FAULT):
            self.grip_params[GP.MOTOR_ENABLE] = 0
        self.axis_params = {}
        self.trace = deque(maxlen=4096)
        for index, axis in enumerate(c.AXES):
            spec = config.axes[axis]
            ramp = 300 if index == Channel.X else 1600
            self.axis_params[index] = dict(zip(MP, (
                spec.speed_rpm, ramp, ramp, spec.direction, frames.scaled(spec.max_mm, 1000),
                spec.switch_polarity, spec.scale_num, spec.scale_den)))
            self.switch_units[index] = self._to_units(index, -5000)
            saved = (pose or {}).get(axis, {})
            if "pos_mm" in saved:
                self.axis_units[index] = self._to_units(index, frames.scaled(saved["pos_mm"], 1000))
                if saved.get("homed"):
                    self.homed |= 1 << index
                    self.switch_units[index] = self._to_units(index, -500)
                if saved.get("switch"):
                    self.switches |= 1 << index
        grip = (pose or {}).get("grip", {})
        if grip.get("homed"):
            self.homed |= c.MASK_GRIP
        if "distance_mm" in grip:
            self.grip_position = frames.scaled(grip["distance_mm"], 100)
        if "angle_deg" in grip:
            self.grip_angle = frames.scaled(grip["angle_deg"], 10)

    @synchronized
    def inject(self, command, *, result=R.OK, delay_s=None, timeout=False, drop_replies=0, stall=False):
        """Apply a one-shot outcome to the next admitted command of this type."""
        if (delay_s is not None and (not isfinite(delay_s) or delay_s < 0)) or drop_replies < 0:
            raise ValueError("注入延迟和丢帧数必须非负")
        self._injections[C(command)].append(_Injection(R(result), delay_s, timeout,
                                                       drop_replies, stall))

    @synchronized
    def set_switch(self, axis, active):
        bit = 1 << c.AXES.index(axis)
        self.switches = (self.switches | bit) if active else (self.switches & ~bit)

    @synchronized
    def set_slave_online(self, online):
        self._peer_loss_pending |= self.slave_online and not online
        self.slave_online = bool(online)

    def _mask(self, board):
        return c.BUSY_MASK_ALL if board == c.BOARD_MASTER else c.SLAVE_MASK

    def _status(self, session):
        visible = self._mask(session.board)
        if session.board == c.BOARD_MASTER and not self.slave_online:
            visible &= ~c.SLAVE_MASK
        busy = sum(1 << channel for channel in self._active) & visible
        state = session.latched or (State.BUSY if busy else State.READY)
        return dict(state=state, fault=session.fault, busy_mask=busy, homed_mask=self.homed & visible,
                    sw_mask=self.switches & visible, slave_online=int(
                        session.board == c.BOARD_MASTER and self.slave_online))

    def _result(self, session, command, phase, result):
        status = self._status(session)
        return rpc.result_frame(command, phase, result, status["state"], status["fault"])

    def _output(self, session, record):
        if record.drops:
            record.drops -= 1
            return []
        return [CanFrame(rpc.encode_id(session.board, session.generation, record.sequence, True),
                         record.response)]

    def _stop(self, session, mask, *, reason=None, result=R.CANCELLED):
        recovery = self._active.get(Channel.CONTROL)
        if recovery is not None:
            mask = 0
        selected = (mask or c.BUSY_MASK_ALL) & self._mask(session.board)
        affected = (session,) if session.board == c.BOARD_SLAVE else tuple(self._boards.values())
        if reason is not None or not mask or mask == c.BUSY_MASK_ALL:
            for board in affected:
                if reason is not None:
                    board.latched, board.fault = State.FAULT, reason
                elif board.latched != State.FAULT:
                    board.latched = State.STOPPED
        if selected & c.MASK_GRIP:
            self.grip_params[GP.MOTOR_ENABLE] = 0
        output = []
        for channel, pending in list(self._active.items()):
            if channel == Channel.CONTROL or selected & (1 << channel):
                del self._active[channel]
                record = pending.record
                record.active = False
                record.response = self._result(pending.session, record.request[0], rpc.FAILED, result)
                output.extend(self._output(pending.session, record))
        return output

    @synchronized
    def next_wakeup(self):
        deadlines = [pending.due for pending in self._active.values()]
        deadlines.extend(session.last_contact + rpc.TIMEOUT_S for session in self._boards.values()
                         if session.nonce and not session.released and not session.expired)
        return min(deadlines, default=None)

    @synchronized
    def tick(self, now):
        output = []
        for session in self._boards.values():
            if (session.nonce and not session.released and not session.expired
                    and now - session.last_contact >= rpc.TIMEOUT_S):
                session.expired = True
                output.extend(self._stop(session, 0, reason=R.TIMEOUT, result=R.TIMEOUT))
        if self._peer_loss_pending:
            self._peer_loss_pending = False
            master = self._boards[c.BOARD_MASTER]
            output.extend(self._stop(master, 0, reason=R.TIMEOUT, result=R.TIMEOUT))
        for channel, pending in sorted(self._active.items(), key=lambda item: item[1].due):
            if pending.due > now:
                break
            del self._active[channel]
            record = pending.record
            record.active = False
            command = C(record.request[0])
            result = pending.result
            data = {}
            if result == R.OK:
                result, data = pending.operation()
            if result == R.OK:
                record.response = frames.encode_completed(command, **data)
            else:
                if command == C.RECOVER:
                    output.extend(self._stop(pending.session, 0, reason=result, result=result))
                record.response = self._result(pending.session, command, rpc.FAILED, result)
            self.trace.append(("complete", command, record.sequence, now))
            output.extend(self._output(pending.session, record))
        return output

    def _hello(self, frame, now):
        session = self._boards.get(frame.arbitration_id - rpc.HELLO_REQUEST)
        nonce = int.from_bytes(frame.data[:4], "big")
        if (session is None or not nonce or frame.data != rpc.hello_request(nonce) or
                (session.board == c.BOARD_SLAVE and not self.slave_online)):
            return []
        output = []
        if nonce == session.nonce:
            if session.released or session.expired:
                return []
        else:
            if session.nonce and not (session.released or session.expired):
                output.extend(self._stop(session, 0, reason=R.TIMEOUT))
            session.generation = session.generation % 255 + 1
            session.nonce = nonce
            session.newest = session.released = session.cursor = 0
            session.expired = False
            session.last_contact = now
            session.records = [None] * rpc.CACHE_SIZE
        status = self._status(session)
        output.append(CanFrame(rpc.HELLO_REPLY | session.board,
                               rpc.hello_reply(nonce, session.generation, status["state"],
                                               status["fault"]), False))
        return output

    @synchronized
    def receive(self, frame, now):
        if len(frame.data) != rpc.PAYLOAD_SIZE:
            return []
        if not frame.extended:
            return self._hello(frame, now)
        try:
            board, generation, sequence, _ = rpc.decode_id(frame.arbitration_id, reply=False)
        except ValueError:
            return []
        session = self._boards.get(board)
        if session is None or (board == c.BOARD_SLAVE and not self.slave_online):
            return []
        payload = frame.data
        cmd = payload[0]
        if session.released and (generation != session.generation or sequence != session.released
                                 or cmd != C.RELEASE):
            return []
        valid = session.nonce and generation == session.generation and not session.expired
        if sequence == 0:
            if valid and payload == frames.encode_request(C.HEARTBEAT):
                session.last_contact = now
                self.trace.append(("heartbeat", cmd, 0, now))
                return [CanFrame(rpc.encode_id(board, generation, 0, True),
                                 frames.encode_heartbeat(self._status(session)))]
            return []
        existing = next((rec for rec in session.records if rec and rec.sequence == sequence), None)
        if valid and existing and existing.request == payload:
            self.trace.append(("retry", cmd, sequence, now))
            return self._output(session, existing)
        distance = (sequence - session.newest) & rpc.SEQUENCE_MASK
        if not valid or existing or (session.newest and not 0 < distance < 0x4000):
            if session.generation == 0:
                return []
            reason = R.BAD_COMMAND if valid and existing else R.STALE
            transient = _Record(sequence, payload, self._result(session, cmd, rpc.REJECTED, reason))
            return self._output(session, transient)

        channel = c.channel_of(cmd)
        record = session.allocate(sequence, payload)
        if channel != Channel.INVALID and cmd != C.HEARTBEAT:
            session.last_contact = now
        reason = self._admit(session, channel, payload)
        output = []
        if reason == R.OK:
            command, data = frames.decode_request(payload, wire=True)
            injection = self._injections[command].popleft() if self._injections[command] else _Injection()
            record.drops = injection.drop_replies
            self.trace.append(("admit", command, sequence, now))
            if channel == Channel.CONTROL:
                output.extend(self._control(session, record, command, data, injection, now))
            else:
                delay = injection.delay_s
                if delay is None:
                    delay = self.motion_s if command not in c.POSITION_QUERIES else 0.002
                due = float("inf") if injection.timeout else now + delay
                record.active = True
                operation = self._operation(command, channel, data, injection)
                self._active[channel] = _Pending(session, record, due, operation, injection.result)
                record.response = self._result(session, cmd, rpc.ACCEPTED, R.OK)
        else:
            record.response = self._result(session, cmd, rpc.REJECTED, reason)
        return output + self._output(session, record)

    def _admit(self, session, channel, payload):
        command = payload[0]
        if channel == Channel.INVALID or command == C.HEARTBEAT:
            return R.BAD_COMMAND
        if channel != Channel.CONTROL and channel in self._active:
            return R.BUSY
        if session.latched and channel != Channel.CONTROL and command not in c.POSITION_QUERIES:
            return R.FAULT_LOCKED
        if session.board == c.BOARD_SLAVE and channel == Channel.X:
            return R.BAD_COMMAND
        if session.board == c.BOARD_SLAVE and command == C.LED_SET:
            return R.BAD_COMMAND
        if channel != Channel.CONTROL and Channel.CONTROL in self._active:
            return R.BUSY
        if Channel.Y <= channel <= Channel.GRIP and not self.slave_online:
            return R.NOT_READY
        if channel <= Channel.Z and (command & 7) == 1:
            if not self.homed & (1 << channel):
                return R.NOT_READY
            if int.from_bytes(payload[1:5], "big", signed=True) < 0:
                return R.RANGE
        result, _ = validate_request(payload, admission_only=True)
        if result == R.OK and channel <= Channel.Z and (command & 7) == 1:
            if int.from_bytes(payload[1:5], "big", signed=True) > self.axis_params[channel][MP.MAX_TRAVEL_UM]:
                return R.RANGE
        return result

    def _control(self, session, record, cmd, data, injection, now):
        state = self._status(session)
        result, reply, output = injection.result, {}, []
        if cmd == C.RECOVER:
            if state["busy_mask"] or Channel.CONTROL in self._active:
                result = R.BUSY
            elif session.board == c.BOARD_MASTER and not self.slave_online:
                result = R.NOT_READY
            else:
                delay = self.motion_s if injection.delay_s is None else injection.delay_s
                if injection.timeout or delay >= rpc.RECOVERY_TIMEOUT_S:
                    result, delay = R.TIMEOUT, rpc.RECOVERY_TIMEOUT_S
                record.active = True
                record.response = self._result(session, cmd, rpc.ACCEPTED, R.OK)
                self._active[Channel.CONTROL] = _Pending(
                    session, record, now + delay, lambda: self._recover(session), result)
                return output
            record.response = self._result(session, cmd, rpc.REJECTED, result)
            return output
        if injection.timeout:
            record.drops = float("inf")
            return output
        if result != R.OK:
            record.response = self._result(session, cmd, rpc.FAILED, result)
            return output
        if cmd == C.STATUS:
            reply = state
        elif cmd == C.VERSION:
            reply = dict(zip(("major", "minor", "patch", "board", "version"),
                             (*c.FW_VERSION, session.board, rpc.VERSION)))
        elif cmd in (C.STOP, C.FAULT_STOP):
            mask, reason = data.get("ch_mask", 0), data.get("reason")
            output = self._stop(session, mask, reason=reason)
            reply = dict(data, state=self._status(session)["state"])
        elif cmd == C.RELEASE:
            if state["busy_mask"] or Channel.CONTROL in self._active:
                result = R.BUSY
            else:
                session.released = record.sequence
        elif cmd == C.LED_SET:
            reply = {**data, **{key: min(data[key], c.LED_MAX_COMPONENT) for key in ("r", "g", "b")}}
            rgb = tuple(reply[key] for key in ("r", "g", "b"))
            if data["mode"] == 0:
                self.leds[:] = [rgb] * c.LED_COUNT
            else:
                self.leds[data["index"]] = rgb
        record.response = (frames.encode_completed(cmd, **reply) if result == R.OK else
                           self._result(session, cmd, rpc.REJECTED, result))
        return output

    def _recover(self, session):
        for board in self._boards.values():
            if session.board == c.BOARD_MASTER or board is session:
                board.latched, board.fault = State.READY, 0
        mask = self._mask(session.board)
        for axis in range(3):
            if mask & (1 << axis):
                self.enabled[axis] = True
        self.axis_faults &= ~mask
        self.grip_params[GP.MOTOR_ENABLE] = 1
        return R.OK, dict(state=State.READY, fault=0)

    def _operation(self, command, channel, data, injection):
        if channel <= Channel.Z:
            return lambda: self._axis(command, channel, data)
        return lambda: self._grip(command, data, injection)

    def _to_units(self, channel, um):
        params = self.axis_params[channel]
        return _truncated(um * params[MP.SCALE_NUM] * params[MP.DIRECTION],
                          1000 * params[MP.SCALE_DEN])

    def _to_um(self, channel, units):
        params = self.axis_params[channel]
        return _truncated(units * params[MP.DIRECTION] * 1000 * params[MP.SCALE_DEN],
                          params[MP.SCALE_NUM])

    def _axis(self, command, channel, data):
        op, bit = command & 7, 1 << channel
        params = self.axis_params[channel]
        if op <= 3 and self.axis_faults & bit:
            return R.DRIVE_ERROR, {}
        if op <= 3 and not self.enabled[channel]:
            return R.NOT_READY, {}
        old = self.axis_units[channel]
        if op in (0, 3):
            self.axis_units[channel] = 0
            self.homed |= bit
            if op == 0 and data["mode"] == 0:
                self.switch_units[channel] = self._to_units(channel, -500)
                self.switches &= ~bit
            else:
                self.switch_units[channel] -= old
        elif op in (1, 2):
            wanted_um = data["target_mm"] if op == 1 else data["delta_mm"]
            requested = self._to_units(channel, wanted_um)
            target = requested if op == 1 else old + requested
            if not -(2**31) <= requested < 2**31 or not -(2**31) <= target < 2**31:
                return R.RANGE, {}
            direction = params[MP.DIRECTION]
            if op == 2 and self.homed & bit:
                end_um = self._to_um(channel, old) + wanted_um
                limit_um = params[MP.MAX_TRAVEL_UM]
                if (not 0 <= end_um <= limit_um or
                        not 0 <= target * direction <= self._to_units(channel, limit_um) * direction):
                    return R.RANGE, {}
            travel = (target - old) * direction
            if travel and self.switches & bit and (
                    travel < 0 or not data["flags"] & c.MOVE_ALLOW_SW_EXIT):
                return R.LIMIT_HIT, {}
            if travel < 0 and (target - self.switch_units[channel]) * direction <= 0:
                self.axis_units[channel] = self.switch_units[channel]
                self.switches |= bit
                return R.LIMIT_HIT, {}
            if travel > 0:
                self.switches &= ~bit
            self.axis_units[channel] = target
        elif op in (5, 6):
            idx = data["param_id"]
            if idx not in params:
                return R.RANGE, {}
            if op == 5:
                updated = {**params, idx: data["value"]}
                if not motion_param_valid(channel, idx, data["value"]):
                    return R.RANGE, {}
                units = _truncated(updated[MP.MAX_TRAVEL_UM] * updated[MP.SCALE_NUM] *
                                   updated[MP.DIRECTION], 1000 * updated[MP.SCALE_DEN])
                if not -(2**31) <= units < 2**31 or not units:
                    return R.RANGE, {}
                params[idx] = data["value"]
            return R.OK, dict(param_id=idx, value=params[idx])
        elif op == 7:
            action = data["action"]
            if action == 2:
                self.axis_faults &= ~bit
            if action != 2 or channel != Channel.X:
                self.enabled[channel] = bool(action)
            return R.OK, dict(action=action, drive_ok=int(self.enabled[channel] and
                                                         not self.axis_faults & bit))
        flags = c.POS_HOMED if self.homed & bit else 0
        if op == 4:
            flags |= c.POS_SW if self.switches & bit else 0
            flags |= c.POS_FAULT if self.axis_faults & bit else 0
        pos_um = self._to_um(channel, self.axis_units[channel])
        if not -(2**31) <= pos_um < 2**31:
            return R.RANGE, {}
        return R.OK, dict(pos_mm=pos_um / 1000, flags=flags)

    def _grip(self, command, data, injection):
        initialized = bool(self.homed & c.MASK_GRIP)
        init_state = 5 if initialized else 0
        if command == C.GRIP_GET_STATE:
            return R.OK, dict(init_state=init_state, clamp_state=self.clamp_state,
                              rotation_state=self.rotation_state, distance_mm=self.grip_position / 100)
        if command in (C.GRIP_SET_PARAM, C.GRIP_GET_PARAM):
            idx = data["param_id"]
            if command == C.GRIP_SET_PARAM:
                value = data["value"]
                low, high = GRIP_RANGES[idx - 1]
                if not low <= value <= high:
                    return R.RANGE, {}
                if idx == GP.RESTORE:
                    self.grip_params.update(self._saved_grip)
                    self.homed &= ~c.MASK_GRIP
                elif idx == GP.SAVE:
                    self._saved_grip = dict(self.grip_params)
                elif idx == GP.RESET_MULTITURN:
                    self.grip_angle = 0
                else:
                    self.grip_params[idx] = value
            return R.OK, dict(param_id=idx, value=data.get("value", self.grip_params[idx]))
        if command != C.GRIP_GET_ANGLE:
            if not self.grip_params[GP.MOTOR_ENABLE] or (not initialized and command != C.GRIP_INIT):
                return R.NOT_READY, {}
            if command == C.GRIP_INIT:
                self.homed |= c.MASK_GRIP
                return R.OK, dict(init_state=5)
            if command == C.GRIP_CLAMP:
                if data["speed_mm_s"]:
                    self.grip_params[GP.CLAMP_SPEED] = data["speed_mm_s"]
                if data["current_a"]:
                    self.grip_params[GP.CLAMP_CURRENT] = data["current_a"]
                self.grip_position = data["distance_mm"]
                self.clamp_state = 2 if injection.stall else 0
                return R.OK, dict(clamp_state=self.clamp_state, distance_mm=self.grip_position / 100)
            if data["speed_dps"]:
                self.grip_params[GP.ROT_SPEED] = data["speed_dps"]
            if data["current_a"]:
                self.grip_params[GP.ROT_CURRENT] = data["current_a"] * 10
            angle = data["angle_deg"] + (self.grip_angle if command == C.GRIP_ROTATE_REL else 0)
            if not -(2**31) <= angle < 2**31:
                return R.RANGE, {}
            self.grip_angle = angle
            self.rotation_state = 4 if injection.stall and self.grip_params[GP.STALL_STOP_EN] else 0
        return R.OK, dict(rotation_state=self.rotation_state, angle_deg=self.grip_angle / 10)
