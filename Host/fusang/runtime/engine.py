"""Single CAN reader and serialized TX, with independent RPC waiters."""
import secrets
import threading
from dataclasses import dataclass
from typing import Optional

from ..domain.errors import FusangError, RpcError, StopRequestedError, TransportError
from ..protocol import codes, frames, rpc
from ..protocol.codes import Command as C
from ..protocol.validation import validate_request
from ..transport.backend import CanFrame
from .clock import Clock


@dataclass
class _Request:
    sequence: int
    frame: CanFrame
    channel: int
    label: str
    deadline: float
    retry_at: float
    response: Optional[bytes] = None
    interrupted: bool = False


class RpcEngine:
    def __init__(self, backend, config, *, clock=None):
        self.backend = backend
        self.config = config
        self.clock = clock or Clock()
        self.board = config.can.board
        self.generation = 0
        self._sequence = 0
        self._condition = threading.Condition()
        self._lifecycle = threading.RLock()
        self._pending = {}
        self._thread = None
        self._closing = False
        self._link_error = None
        self._last_rx = 0.0
        self._status = {}

    @property
    def connected(self):
        with self._condition:
            return bool(self.generation and not self._closing and self._link_error is None)

    def status_snapshot(self):
        with self._condition:
            return dict(self._status)

    def connect(self):
        with self._lifecycle:
            if self.connected:
                return self
            if self._thread is not None:
                self.close()
            self.backend.connect()
            try:
                self._handshake()
                with self._condition:
                    self._closing = False
                    self._link_error = None
                    self._last_rx = self.clock.now()
                self._thread = threading.Thread(target=self._read_loop, name="fusang-rpc", daemon=True)
                self._thread.start()
                return self
            except BaseException:
                self.generation = 0
                self.backend.close()
                raise

    def _handshake(self):
        nonce = secrets.randbelow(0xFFFFFFFF) + 1
        request = CanFrame(rpc.HELLO_REQUEST | self.board, rpc.hello_request(nonce), False)
        end = self.clock.now() + self.config.can.handshake_timeout_s
        while self.clock.now() < end:
            self._send(request)
            retry = min(end, self.clock.now() + self.config.can.retry_interval_s)
            while self.clock.now() < retry:
                frame = self.backend.recv(max(0, retry - self.clock.now()))
                if frame is None or frame.extended or frame.arbitration_id != rpc.HELLO_REPLY | self.board:
                    continue
                try:
                    received, generation, state, fault = rpc.decode_hello_reply(frame.data)
                except ValueError:
                    continue
                if received != nonce:
                    continue
                if not generation or state not in codes.BOARD_NAMES:
                    raise RpcError("HELLO 返回无效会话", result=rpc.Result.STALE, board=self.board)
                self.generation, self._sequence = generation, 0
                self._status = dict(state=state, fault=fault, state_name=codes.BOARD_NAMES[state])
                return
        raise RpcError("等待 CAN RPC v2 HELLO 回复超时", result=rpc.Result.TIMEOUT, board=self.board)

    def _read_loop(self):
        heartbeat_at = self.clock.now()
        try:
            while True:
                with self._condition:
                    if self._closing or self._link_error:
                        return
                    now = self.clock.now()
                    if now - self._last_rx >= rpc.TIMEOUT_S:
                        raise RpcError("CAN RPC 心跳回复超时", result=rpc.Result.TIMEOUT)
                    if now >= heartbeat_at:
                        identifier = rpc.encode_id(self.board, self.generation, 0)
                        self._send(CanFrame(identifier, frames.encode_request(C.HEARTBEAT)))
                        heartbeat_at = now + rpc.HEARTBEAT_S
                frame = self.backend.recv(max(0, min(0.05, heartbeat_at - self.clock.now())))
                if frame is not None:
                    with self._condition:
                        self._route(frame)
        except Exception as exc:
            with self._condition:
                self._link_error = exc if isinstance(exc, FusangError) else TransportError(str(exc))
                self._condition.notify_all()

    def _route(self, frame):
        if len(frame.data) != rpc.PAYLOAD_SIZE:
            return
        if not frame.extended:
            if frame.arbitration_id == rpc.HELLO_REPLY | self.board:
                try:
                    nonce, generation, _, _ = rpc.decode_hello_reply(frame.data)
                except ValueError:
                    return
                if nonce == 0 and generation != self.generation:
                    raise RpcError("板卡会话已重启", result=rpc.Result.STALE)
            return
        try:
            board, generation, seq, _ = rpc.decode_id(frame.arbitration_id, reply=True)
        except ValueError:
            return
        if board != self.board or generation != self.generation:
            return
        payload = frame.data
        if seq == 0:
            try:
                self._status = frames.decode_heartbeat(payload)
            except ValueError:
                return
        else:
            pending = self._pending.get(seq)
            if pending is None or payload[1] != pending.frame.data[0]:
                return
            if payload[0] in (rpc.COMPLETED, rpc.REJECTED, rpc.FAILED):
                if pending.response is None:
                    pending.response = payload
                if payload[:2] == bytes((rpc.COMPLETED, C.STATUS)):
                    try:
                        _, self._status = frames.decode_completed(payload)
                    except ValueError:
                        pass
            elif payload[0] not in (rpc.ACCEPTED, rpc.PROGRESS):
                return
        self._last_rx = self.clock.now()
        self._condition.notify_all()

    def _send(self, frame):
        try:
            self.backend.send(frame)
        except OSError as exc:
            raise TransportError(f"发送 CAN 帧失败：{exc}") from exc

    def _submit(self, frame_data, channel, label, timeout_s, *, emergency=False):
        if not self.generation or self._closing:
            raise TransportError("CAN RPC 尚未连接")
        if self._link_error and not emergency:
            raise self._link_error
        if len(frame_data) != rpc.PAYLOAD_SIZE or codes.channel_of(frame_data[0]) != channel:
            raise RpcError(f"{label} 的载荷与通道不匹配", result=rpc.Result.BAD_COMMAND)
        while True:
            self._sequence = self._sequence % rpc.SEQUENCE_MASK + 1
            if self._sequence not in self._pending:
                break
        sequence = self._sequence
        frame = CanFrame(rpc.encode_id(self.board, self.generation, sequence), frame_data)
        now = self.clock.now()
        request = _Request(sequence, frame, channel, label, now + timeout_s,
                           now + self.config.can.retry_interval_s)
        self._pending[sequence] = request
        try:
            self._send(frame)
        except BaseException:
            del self._pending[sequence]
            raise
        return request

    def _describe(self, pending):
        return dict(branch=pending.label, channel=codes.Channel(pending.channel).name,
                    command=C(pending.frame.data[0]).name, sequence=pending.sequence)

    def _check(self, pending, now, stop_event=None):
        details = self._describe(pending)
        if pending.interrupted or (stop_event is not None and stop_event.is_set()):
            raise StopRequestedError(f"{pending.label} 已被操作员停止", **details)
        payload = pending.response
        if payload is not None:
            if payload[0] != rpc.COMPLETED:
                if payload[2] == rpc.Result.CANCELLED:
                    raise StopRequestedError(f"{pending.label} 已取消", **details)
                message = rpc.RESULTS.get(payload[2], "未知结果码")
                raise RpcError(f"{pending.label}：{message}", result=payload[2], phase=payload[0],
                               state=payload[3], fault=payload[4], **details)
            try:
                _, result = frames.decode_completed(payload)
            except ValueError as exc:
                raise RpcError(f"{pending.label} 完成回复格式错误：{exc}", **details) from exc
            return result
        if self._link_error:
            cause = self._link_error
            error_code = cause.result if isinstance(cause, RpcError) else None
            raise RpcError(f"{pending.label}：{cause}", result=error_code, **details) from cause
        if self._closing:
            raise TransportError(f"{pending.label} 的会话已关闭", **details)
        if now >= pending.deadline:
            raise RpcError(f"{pending.label} 等待 A1 完成回复超时", result=rpc.Result.TIMEOUT, **details)
        return None

    def _wait(self, requests, stop_event=None):
        completed = {}
        while len(completed) < len(requests):
            now = self.clock.now()
            for pending in requests:
                if pending.sequence in completed:
                    continue
                result = self._check(pending, now, stop_event)
                if result is not None:
                    completed[pending.sequence] = result
            outstanding = [pending for pending in requests if pending.sequence not in completed]
            for pending in outstanding:
                if now >= pending.retry_at:
                    try:
                        self._send(pending.frame)
                    except FusangError as exc:
                        raise RpcError(f"{pending.label} 重发失败：{exc}",
                                       **self._describe(pending)) from exc
                    pending.retry_at = now + self.config.can.retry_interval_s
            if outstanding:
                deadline = min(min(p.deadline, p.retry_at) for p in outstanding)
                self._condition.wait(max(0, min(0.05, deadline - self.clock.now())))
        return tuple(completed[p.sequence] for p in requests)

    def _one(self, payload, channel, label, timeout, stop_event=None):
        with self._condition:
            if stop_event is not None and stop_event.is_set():
                raise StopRequestedError(f"{label} 已停止", branch=label)
            pending = self._submit(payload, channel, label, timeout)
            try:
                return self._wait([pending], stop_event)[0]
            finally:
                self._pending.pop(pending.sequence, None)

    def execute(self, action, *, timeout_s=None, stop_event=None):
        if timeout_s is None:
            timeout_s = (self.config.can.reply_timeout_s if action.channel == codes.Channel.CONTROL
                         else self.config.can.motion_timeout_s)
        return self._one(action.frame, action.channel, action.id, timeout_s, stop_event)

    def execute_parallel(self, actions, *, timeout_s=None, stop_event=None):
        actions = tuple(actions)
        channels = {a.channel for a in actions}
        if not (2 <= len(actions) <= 4 and len(channels) == len(actions)
                and all(0 <= channel < codes.MOTION_CHANNELS for channel in channels)):
            raise RpcError("并行组必须包含 2..4 个不同运动通道", result=rpc.Result.BAD_COMMAND)
        timeout = self.config.can.motion_timeout_s if timeout_s is None else timeout_s
        pending = []
        with self._condition:
            try:
                for action in actions:
                    if stop_event is not None and stop_event.is_set():
                        raise StopRequestedError(f"{action.id} 已停止", branch=action.id,
                                                 channel=codes.Channel(action.channel).name)
                    try:
                        pending.append(self._submit(action.frame, action.channel, action.id, timeout))
                    except FusangError as exc:
                        raise RpcError(f"{action.id} 发送失败：{exc}", branch=action.id,
                                       channel=codes.Channel(action.channel).name,
                                       command=C(action.frame[0]).name) from exc
                return self._wait(pending, stop_event)
            except BaseException as exc:
                try:
                    self._stop_locked(0)
                except FusangError as stop_error:
                    if isinstance(exc, FusangError):
                        exc.details["stop_error"] = str(stop_error)
                raise
            finally:
                for item in pending:
                    self._pending.pop(item.sequence, None)

    def _control(self, command, *, timeout_s=None, **values):
        timeout = self.config.can.reply_timeout_s if timeout_s is None else timeout_s
        return self._one(frames.encode_request(command, **values), codes.Channel.CONTROL,
                         command.name, timeout)

    def query_status(self):
        return self._control(C.STATUS)

    def get_version(self):
        return self._control(C.VERSION)

    def _stop_locked(self, ch_mask):
        payload = frames.encode_request(C.STOP, ch_mask=ch_mask)
        reason, _ = validate_request(payload)
        if reason != rpc.Result.OK:
            raise RpcError("STOP 通道掩码无效", result=reason)
        mask = ch_mask or codes.BUSY_MASK_ALL
        request = None
        try:
            request = self._submit(payload, codes.Channel.CONTROL, C.STOP.name,
                                   self.config.can.reply_timeout_s, emergency=True)
            for other in self._pending.values():
                if (other.channel < codes.MOTION_CHANNELS and mask & (1 << other.channel)
                        or other.frame.data[0] == C.RECOVER):
                    other.interrupted = True
            self._condition.notify_all()
            return self._wait([request])[0]
        except FusangError as exc:
            # If STOP cannot be confirmed, stop renewing the firmware's watchdog lease.
            self._link_error = exc
            self._condition.notify_all()
            raise
        finally:
            if request is not None:
                self._pending.pop(request.sequence, None)

    def stop(self, ch_mask=0):
        with self._condition:
            return self._stop_locked(ch_mask)

    def recover(self):
        timeout = min(self.config.can.motion_timeout_s,
                      rpc.RECOVERY_TIMEOUT_S + self.config.can.reply_timeout_s)
        try:
            return self._control(C.RECOVER, timeout_s=timeout)
        except StopRequestedError:
            raise
        except FusangError as exc:
            # A terminal firmware reply already settled recovery. If it never
            # arrived, request STOP before letting the caller use the session.
            if exc.details.get("phase") not in (rpc.REJECTED, rpc.FAILED):
                try:
                    self.stop()
                except FusangError as stop_error:
                    exc.details["stop_error"] = str(stop_error)
            raise

    def set_led(self, r, g, b, *, mode=0, index=0):
        return self._control(C.LED_SET, mode=mode, index=index, r=r, g=g, b=b)

    def close(self):
        with self._lifecycle:
            try:
                if self.connected:
                    with self._condition:
                        moving = any(p.channel < codes.MOTION_CHANNELS or p.frame.data[0] == C.RECOVER
                                     for p in self._pending.values())
                    if moving:
                        self.stop()
                    self._control(C.RELEASE)
            except FusangError:
                # The firmware watchdog stops the device if release cannot be confirmed.
                pass
            finally:
                with self._condition:
                    self._closing = True
                    self._condition.notify_all()
                if self._thread is not None:
                    self._thread.join()
                    self._thread = None
                self.generation = 0
                self.backend.close()

    def __enter__(self):
        return self.connect()

    def __exit__(self, *exc):
        self.close()
