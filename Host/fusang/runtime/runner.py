from threading import Event

from ..domain.commands import ParallelStep, WaitStep
from ..domain.errors import FusangError, StopRequestedError
from ..protocol import codes
from ..protocol.codes import GripParam


def pose_fields(action, reply):
    if action.channel <= codes.Channel.Z and "pos_mm" in reply:
        values = {key: reply[key] for key in ("pos_mm", "homed")}
        if action.frame[0] in codes.POSITION_QUERIES:
            values.update(switch=reply["switch"], drive_fault=reply["drive_fault"])
        return {codes.AXES[action.channel]: values}
    if action.channel == codes.Channel.GRIP:
        values = {key: reply[key] for key in
                  ("distance_mm", "angle_deg", "clamp_state", "rotation_state", "init_state")
                  if key in reply}
        if "init_state" in values:
            values["homed"] = values["init_state"] == 5
        if action.frame[0] == codes.Command.GRIP_SET_PARAM:
            if reply["param_id"] == GripParam.RESTORE:
                values.update(init_state=0, homed=False)
            elif reply["param_id"] == GripParam.RESET_MULTITURN:
                values["angle_deg"] = 0
        return {"grip": values} if values else {}
    return {}


class WorkflowRunner:
    def __init__(self, engine, state, checkpoint, pose, events):
        self.engine = engine
        self.state = state
        self.checkpoint = checkpoint
        self.pose = pose
        self.events = events
        self.pause_requested = Event()
        self.stop_requested = Event()

    def pause(self):
        self.pause_requested.set()

    def request_stop(self):
        self.stop_requested.set()

    def _check_stop(self):
        if self.stop_requested.is_set():
            raise StopRequestedError("工艺已停止")

    def run(self, plan, *, start=0, params=None):
        index = start
        fields = dict(plan=plan.id, total=len(plan.steps), params=params or {})
        try:
            self.checkpoint.save(plan, start, resumable=False)
            self.state.write("running", next_index=start, **fields)
            self.events.emit("run_start", next_index=start, **fields)
            for index in range(start, len(plan.steps)):
                self._check_stop()
                if self.pause_requested.is_set():
                    self.checkpoint.save(plan, index, resumable=True)
                    snapshot = self.state.write("paused", next_index=index, **fields)
                    self.events.emit("pause", next_index=index, **fields)
                    return snapshot
                step = plan.steps[index]
                kind = ("parallel" if isinstance(step, ParallelStep) else
                        "wait" if isinstance(step, WaitStep) else step.type.value)
                self.state.write("running", next_index=index, step=step.id, **fields)
                self.events.emit("step_start", index=index, step=step.id, title=step.title, kind=kind)
                result = self._step(step)
                self.events.emit("step_done", index=index, step=step.id, reply=result)
            self._check_stop()
            self.checkpoint.clear()
            self.events.emit("finished", **fields)
            return self.state.write("finished", next_index=len(plan.steps), **fields)
        except BaseException as exc:
            if not isinstance(exc, StopRequestedError):
                # Parallel execution stops inside the engine, before this persistence path.
                if not (0 <= index < len(plan.steps) and isinstance(plan.steps[index], ParallelStep)
                        and isinstance(exc, FusangError) and exc.details.get("branch")):
                    try:
                        self.engine.stop()
                    except FusangError as stop_error:
                        if isinstance(exc, FusangError):
                            exc.details["stop_error"] = str(stop_error)
            self.checkpoint.save(plan, index, resumable=False)
            details = exc.as_dict() if isinstance(exc, FusangError) else {"message": str(exc)}
            status = "stopped" if isinstance(exc, StopRequestedError) else "error"
            self.state.write(status, next_index=index, **fields, error=details)
            self.events.emit("error", index=index, **details)
            raise

    def _step(self, step):
        if isinstance(step, WaitStep):
            self.stop_requested.wait(step.seconds)
            self._check_stop()
            return None
        if isinstance(step, ParallelStep):
            replies = self.engine.execute_parallel(step.actions, stop_event=self.stop_requested)
            pose = {}
            for action, reply in zip(step.actions, replies):
                pose.update(pose_fields(action, reply))
            if pose:
                self.pose.merge(**pose)
            return replies
        reply = self.engine.execute(step, stop_event=self.stop_requested)
        pose = pose_fields(step, reply)
        if pose:
            self.pose.merge(**pose)
        return reply
