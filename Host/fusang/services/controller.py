import threading
from contextlib import contextmanager
from dataclasses import dataclass, field

from ..config.defaults import DEFAULT_BACKEND, DEFINITIONS_DIR, STATE_DIR
from ..domain.commands import CompiledPlan
from ..domain.errors import BusBusyError, FusangError, PreflightError, RpcError, StopRequestedError
from ..protocol import codes, rpc
from ..protocol.simulation import SimulatedBoards
from ..runtime.engine import RpcEngine
from ..runtime.events import EventLog
from ..runtime.runner import WorkflowRunner, pose_fields
from ..state.checkpoint import CheckpointStore
from ..state.pose import AxisPoseStore, TaughtPointStore, state_directory
from ..state.runtime_state import DeviceRuntimeState
from ..transport.controlcan import ControlCanBackend
from ..transport.lock import BusLock
from ..transport.simulator import SimulatorBackend
from ..transport.socketcan import SocketCanBackend
from ..workflow.compiler import compile_action
from ..workflow.schema import Location, name, number
from .catalog import Catalog
from .preflight import check_plan

BACKENDS = ("simulate", "controlcan", "socketcan")


@dataclass
class _ManualOperation:
    channel: int
    cancel: threading.Event = field(default_factory=threading.Event)
    full_stop: bool = False


class Controller:
    def __init__(self, config, *, backend=DEFAULT_BACKEND, definitions=DEFINITIONS_DIR,
                 state_root=STATE_DIR, events=None, simulator_options=None, yz_only=False):
        self.config = config
        self.definitions = definitions
        self.state_root = state_root
        self.events = events if events is not None else EventLog()
        self.simulator_options = simulator_options or {}
        self.yz_only = bool(yz_only)
        self._operations = threading.Lock()
        self._poll_lock = threading.Lock()
        self._poll_cancel = threading.Event()
        self._guard = threading.RLock()
        self._engine = None
        self._state_lock = None
        self._worker = None
        self._runner = None
        self._manual = None
        self._simulated_boards = None
        self._select(backend)

    def _select(self, backend):
        if backend not in BACKENDS:
            Location("connection", "$.backend").fail("未知 CAN 后端")
        self.backend = backend
        simulated = backend == "simulate"
        self.pose = AxisPoseStore(self.state_root, simulate=simulated)
        self.runtime_state = DeviceRuntimeState(self.state_root, simulate=simulated, repair=False)
        self.checkpoint = CheckpointStore(self.state_root, simulate=simulated)
        self.catalog = Catalog(self.definitions, TaughtPointStore(self.state_root, simulate=simulated))

    def _new_state_lock(self):
        return BusLock(state_directory(self.state_root, self.backend == "simulate") / "session.lock")

    @contextmanager
    def _exclusive(self):
        if not self._operations.acquire(timeout=0.05):
            raise BusBusyError("有工艺或操作正在执行")
        self._poll_cancel.set()
        try:
            with self._poll_lock:
                pass
            yield
        finally:
            self._poll_cancel.clear()
            self._operations.release()

    def repair_state(self):
        with self._exclusive():
            try:
                with self._new_state_lock():
                    self.runtime_state.restore()
            except BusBusyError:
                # Another process owns this runtime state.
                return

    def _clear_stale_host_fault(self, snapshot):
        if (self.yz_only and snapshot.get("state") in (codes.BoardState.READY, codes.BoardState.BUSY)
                and self.runtime_state.read_snapshot()["status"] in ("stopped", "error")):
            self.runtime_state.write("idle")

    def set_yz_only(self, enabled):
        with self._guard:
            self.yz_only = bool(enabled)
            engine = self._engine
        if engine is not None and engine.connected:
            self._clear_stale_host_fault(engine.status_snapshot())
        return self.status()

    def connect(self, backend=None):
        with self._exclusive():
            selection = self.backend if backend is None else backend
            if selection not in BACKENDS:
                Location("connection", "$.backend").fail("未知 CAN 后端")
            if self._engine and self._engine.connected and selection == self.backend:
                return self.status()
            self._disconnect()
            with self._guard:
                self._select(selection)
            lock = self._new_state_lock()
            lock.acquire()
            engine = None
            try:
                self.runtime_state.restore()
                if selection == "simulate":
                    if self._simulated_boards is None:
                        state = self.runtime_state.read_snapshot()["status"]
                        initial = {"stopped": codes.BoardState.STOPPED, "error": codes.BoardState.FAULT}
                        self._simulated_boards = SimulatedBoards(
                            self.config, pose=self.pose.read_snapshot(),
                            initial_state=initial.get(state, codes.BoardState.READY),
                            **self.simulator_options)
                    device = SimulatorBackend(self._simulated_boards)
                elif selection == "controlcan":
                    device = ControlCanBackend(self.config.can)
                else:
                    device = SocketCanBackend(self.config.can.interface)
                engine = RpcEngine(device, self.config)
                engine.connect()
                engine.query_status()
                self._clear_stale_host_fault(engine.status_snapshot())
                with self._guard:
                    self._engine, self._state_lock = engine, lock
            except BaseException:
                try:
                    if engine is not None:
                        engine.close()
                finally:
                    lock.close()
                raise
            self.events.emit("connected", backend=selection, board=self.config.can.board,
                             generation=engine.generation)
            return self.status()

    def _disconnect(self):
        with self._guard:
            engine, lock = self._engine, self._state_lock
            self._engine = self._state_lock = None
        try:
            if engine is not None:
                engine.close()
                self.events.emit("disconnected")
        finally:
            if lock is not None:
                lock.close()

    def disconnect(self):
        with self._exclusive():
            self._disconnect()
            return self.status()

    def close(self):
        with self._guard:
            worker, runner, engine = self._worker, self._runner, self._engine
            manual = self._manual
            if runner is not None:
                runner.request_stop()
            if manual is not None:
                manual.full_stop = True
                manual.cancel.set()
        try:
            if engine is not None and (runner is not None or manual is not None):
                engine.stop()
        except FusangError:
            pass
        if worker is not None and worker.is_alive():
            worker.join()
        with self._operations:
            self._poll_cancel.set()
            try:
                with self._poll_lock:
                    pass
                self._disconnect()
            finally:
                self._poll_cancel.clear()

    def _require_engine(self, *, emergency=False):
        with self._guard:
            engine = self._engine
        if engine is None or not (emergency or engine.connected):
            raise PreflightError("请先连接设备")
        return engine

    def _slave_available(self, status):
        return self.config.can.board == codes.BOARD_SLAVE or bool(status.get("slave_online"))

    def _read_axes(self, engine, status, *, axes=None, strict=True, cancel=None):
        if axes is None:
            axes = ("y", "z") if self.yz_only else codes.AXES
        replies = {}
        for axis in axes:
            if cancel is not None and cancel.is_set():
                break
            idx = codes.AXES.index(axis)
            if ((idx == 0 and self.config.can.board == codes.BOARD_SLAVE) or
                    (idx > 0 and not self._slave_available(status)) or
                    status.get("busy_mask", 0) & (1 << idx)):
                continue
            action = compile_action({"type": "get_pos", "axis": axis}, Location("position"))
            try:
                reply = engine.execute(action, timeout_s=self.config.can.reply_timeout_s)
            except FusangError:
                if strict:
                    raise
            else:
                replies.update(pose_fields(action, reply))
        return replies

    def status(self, *, live=False):
        with self._guard:
            engine, pose, state, checkpoint = self._engine, self.pose, self.runtime_state, self.checkpoint
            backend = self.backend
        snapshot = engine.status_snapshot() if engine else {}
        connected = bool(engine and engine.connected)
        positions = pose.read_snapshot()
        if live and connected and not self._poll_cancel.is_set() and self._poll_lock.acquire(blocking=False):
            try:
                if not self._poll_cancel.is_set() and engine is self._engine:
                    fresh = self._read_axes(engine, snapshot, strict=False, cancel=self._poll_cancel)
                    positions.update(fresh)
            finally:
                self._poll_lock.release()
        return {"connected": connected, "backend": backend, "board": self.config.can.board,
                "yz_only": self.yz_only,
                "master_online": connected and self.config.can.board == codes.BOARD_MASTER,
                "slave_online": connected and self._slave_available(snapshot),
                "generation": engine.generation if connected else None, "device": snapshot,
                "pose": positions, "runtime": state.read_snapshot(),
                "checkpoint": checkpoint.read_snapshot()}

    def query(self):
        self._require_engine().query_status()
        return self.status(live=True)

    def version(self):
        return self._require_engine().get_version()

    def action(self, action_data):
        action = compile_action(action_data, Location("action"))
        if self.yz_only and action.channel in (codes.Channel.X, codes.Channel.GRIP):
            raise PreflightError("当前处于「仅调 Y/Z」模式，已忽略 X 轴与夹爪操作")
        command = codes.Command(action.frame[0])
        query = command in (*codes.POSITION_QUERIES, codes.Command.GRIP_GET_STATE,
                            codes.Command.GRIP_GET_ANGLE, codes.Command.GRIP_GET_PARAM,
                            codes.Command.X_GET_MOTION, codes.Command.Y_GET_MOTION,
                            codes.Command.Z_GET_MOTION)
        controls = action.channel == codes.Channel.CONTROL
        with self._exclusive():
            engine = self._require_engine()
            manual = _ManualOperation(action.channel)
            with self._guard:
                self._manual = manual
            try:
                if not controls and not query:
                    status = engine.query_status()
                    self._ready(status)
                    axes = (codes.AXES[action.channel],) if (
                        action.type.value == "move_rel" and action.channel <= codes.Channel.Z
                        and status["homed_mask"] & (1 << action.channel)) else ()
                    positions = self._read_axes(engine, status, axes=axes)
                    check_plan(CompiledPlan(action.id, action.title, (action,), ""), self.config,
                               homed_mask=status["homed_mask"], pose=positions,
                               slave_online=self._slave_available(status))
                before = self.runtime_state.read_snapshot()
                track = not (query or controls)
                if manual.cancel.is_set():
                    exc = StopRequestedError(f"{action.id} 已停止", branch=action.id)
                    if manual.full_stop:
                        self.runtime_state.write("stopped", error=exc.as_dict())
                    raise exc
                if track:
                    self.runtime_state.write("running", step=action.id)
                self.events.emit("action_start", step=action.id)
                try:
                    result = engine.execute(action, stop_event=manual.cancel,
                                            timeout_s=self.config.can.reply_timeout_s if query else None)
                    changed = pose_fields(action, result)
                    if changed:
                        self.pose.merge(**changed)
                except BaseException as exc:
                    if track:
                        self._manual_error(engine, before, exc, full_stop=manual.full_stop,
                                           channel=action.channel)
                    elif isinstance(exc, FusangError):
                        self.events.emit("error", step=action.id, **exc.as_dict())
                    raise
                else:
                    if track:
                        self.runtime_state.write(before["status"], **before)
                self.events.emit("action_done", step=action.id, reply=result)
                return result
            finally:
                with self._guard:
                    self._manual = None

    def _manual_error(self, engine, before, exc, *, full_stop, channel=None):
        if isinstance(exc, RpcError) and exc.details.get("phase") == rpc.REJECTED:
            self.runtime_state.write(before["status"], **before)
        elif isinstance(exc, StopRequestedError):
            if full_stop:
                self.runtime_state.write("stopped", error=exc.as_dict())
            else:
                self.runtime_state.write(before["status"], **before)
        elif self.yz_only and channel in (codes.Channel.Y, codes.Channel.Z):
            if not (isinstance(exc, RpcError) and exc.details.get("phase") == rpc.FAILED):
                try:
                    engine.stop(1 << channel)
                except FusangError as stop_error:
                    if isinstance(exc, FusangError):
                        exc.details["stop_error"] = str(stop_error)
            self.runtime_state.write(before["status"], **before)
        else:
            try:
                engine.stop()
            except FusangError as stop_error:
                if isinstance(exc, FusangError):
                    exc.details["stop_error"] = str(stop_error)
            self.runtime_state.write("error", error=exc.as_dict() if isinstance(exc, FusangError)
                                     else {"message": str(exc)})
        self.events.emit("error", **(exc.as_dict() if isinstance(exc, FusangError)
                                     else {"message": str(exc)}))

    def stop(self, ch_mask=0):
        if type(ch_mask) is not int or not 0 <= ch_mask <= codes.BUSY_MASK_ALL:
            Location("stop", "$.ch_mask").fail("通道掩码必须为 0..15 的整数")
        engine = self._require_engine(emergency=True)
        mask = ch_mask or codes.BUSY_MASK_ALL
        with self._guard:
            if self._runner:
                self._runner.request_stop()
                # A workflow's emergency stop always stops the complete machine.
                ch_mask, mask = 0, codes.BUSY_MASK_ALL
            if self._manual and mask & (1 << self._manual.channel):
                self._manual.full_stop |= mask == codes.BUSY_MASK_ALL
                self._manual.cancel.set()
        try:
            result = engine.stop(ch_mask)
        except FusangError as exc:
            self.events.emit("error", **exc.as_dict())
            raise
        if mask == codes.BUSY_MASK_ALL and self._operations.acquire(blocking=False):
            try:
                if self._engine is engine:
                    self.checkpoint.clear()
                    self.runtime_state.write("stopped")
            finally:
                self._operations.release()
        self.events.emit("stopped", ch_mask=ch_mask)
        return result

    def recover(self):
        with self._exclusive():
            try:
                result = self._require_engine().recover()
            except FusangError as exc:
                self.events.emit("error", step="recover", **exc.as_dict())
                raise
            if self.runtime_state.read_snapshot()["status"] in ("stopped", "error"):
                self.runtime_state.write("idle")
            self.events.emit("recovered", **result)
            return result

    def _ready(self, status):
        if self.runtime_state.read_snapshot()["status"] in ("stopped", "error") or (
                status["state"] not in (codes.BoardState.READY, codes.BoardState.BUSY)):
            raise PreflightError("设备处于停止或故障状态，请先恢复")

    def teach_point(self, point_name):
        field = Location("teach")
        name(point_name, field.at("name"))
        with self._exclusive():
            engine = self._require_engine()
            status = engine.query_status()
            if status["busy_mask"] or status["homed_mask"] & codes.SW_MASK_ALL != codes.SW_MASK_ALL:
                raise PreflightError("保存点位前需要三轴已回零且空闲")
            positions = self._read_axes(engine, status)
            point = {}
            for axis in codes.AXES:
                if axis not in positions or not positions[axis]["homed"]:
                    raise PreflightError(f"无法确认 {axis.upper()} 轴回零或实时坐标")
                spec = self.config.axes[axis]
                point[axis] = number(positions[axis]["pos_mm"], field.at(axis),
                                     spec.min_mm, spec.max_mm)
            self.catalog.taught.save(point_name, point)
            self.events.emit("point_saved", name=point_name, point=point)
            return point

    def preview(self, key, params=None):
        return self.catalog.describe(self.catalog.compile(key, params))

    def preflight(self, key, params=None):
        with self._exclusive():
            plan = self.catalog.compile(key, params)
            return self._check(plan)

    def _check(self, plan, start=0):
        engine = self._require_engine()
        status = engine.query_status()
        self._ready(status)
        positions = self._read_axes(engine, status)
        return check_plan(plan, self.config, homed_mask=status["homed_mask"], pose=positions,
                          start=start, slave_online=self._slave_available(status))

    def start(self, key=None, params=None, *, resume=False, background=True):
        if not self._operations.acquire(timeout=0.05):
            raise BusBusyError("有工艺或操作正在执行")
        self._poll_cancel.set()
        runner = None
        handed_off = False
        try:
            with self._poll_lock:
                pass
            engine = self._require_engine()
            if resume:
                saved = self.runtime_state.read_snapshot()
                if saved["status"] != "paused":
                    raise PreflightError("工艺当前没有边界暂停记录")
                key, params = saved["plan"], saved.get("params")
            runner = WorkflowRunner(engine, self.runtime_state, self.checkpoint, self.pose, self.events)
            with self._guard:
                self._runner = runner
            plan = self.catalog.compile(key, params)
            index = self.checkpoint.resume_index(plan) if resume else 0
            self._check(plan, index)
            if runner.stop_requested.is_set():
                self.runtime_state.write("stopped")
                raise StopRequestedError("工艺在预检期间已停止")
            if not background:
                return runner.run(plan, start=index, params=params)
            worker = threading.Thread(target=self._background, args=(runner, plan, index, params),
                                      name="fusang-workflow")
            with self._guard:
                self._worker = worker
                worker.start()
            handed_off = True
            return {"plan": plan.id, "next_index": index, "total": len(plan.steps)}
        finally:
            if not handed_off:
                with self._guard:
                    self._runner = self._worker = None
                self._poll_cancel.clear()
                self._operations.release()

    def _background(self, runner, plan, index, params):
        try:
            runner.run(plan, start=index, params=params)
        except Exception:
            # The runner emits structured errors and persists the failure.
            pass
        finally:
            with self._guard:
                self._runner = self._worker = None
            self._poll_cancel.clear()
            self._operations.release()

    def pause(self):
        with self._guard:
            if self._runner is None:
                raise PreflightError("没有正在执行的工艺")
            self._runner.pause()
        return {"pause_requested": True}

    def forget(self):
        with self._exclusive():
            if self._engine is not None:
                raise PreflightError("请先断开设备连接再清除运行记录")
            with self._new_state_lock():
                self.pose.clear()
                self.checkpoint.clear()
                self.runtime_state.clear()
                if self.backend == "simulate":
                    self._simulated_boards = None
