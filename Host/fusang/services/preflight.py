"""Pure forward check of the exact frames that will be executed."""
from ..domain.commands import ParallelStep, WaitStep
from ..domain.errors import PreflightError
from ..protocol import codes, frames
from ..protocol.codes import Command as C, Channel
from ..protocol.validation import optional_range


def check_plan(plan, config, *, homed_mask=0, pose=None, start=0, slave_online=True):
    pose = pose or {}
    homed = homed_mask
    positions = {axis: pose.get(axis, {}).get("pos_mm") for axis in codes.AXES}
    limits = {axis: frames.scaled(config.axes[axis].max_mm, 1000) for axis in codes.AXES}
    for step in plan.steps[start:]:
        if isinstance(step, WaitStep):
            continue
        actions = step.actions if isinstance(step, ParallelStep) else (step,)
        channels = {action.channel for action in actions}
        if isinstance(step, ParallelStep) and (not 2 <= len(actions) <= 4
                or len(channels) != len(actions) or any(ch >= codes.MOTION_CHANNELS for ch in channels)):
            raise PreflightError(f"{step.id} 并行通道冲突或数量无效", step=step.id)
        for action in actions:
            command, flags = frames.decode_request(action.frame, wire=True)
            channel = codes.channel_of(command)

            def reject(message):
                raise PreflightError(f"{action.id}：{message}", step=step.id,
                                     branch=action.id, channel=channel.name)

            if channel != action.channel or channel == Channel.INVALID:
                reject("载荷和通道不匹配")
            if (Channel.Y <= channel <= Channel.GRIP and not slave_online
                    or channel == Channel.X and config.can.board == codes.BOARD_SLAVE):
                reject("目标板卡离线或不负责当前通道")
            if channel <= Channel.Z:
                axis = codes.AXES[channel]
                bit = 1 << channel
                op = command & 7
                if op in (0, 3):
                    homed |= bit
                    positions[axis] = 0
                elif op in (1, 2):
                    start_mm = positions[axis]
                    if op == 1:
                        if not homed & bit:
                            reject(f"{axis.upper()} 轴还未回零")
                        endpoint = flags["target_mm"]
                    elif start_mm is not None:
                        endpoint = frames.scaled(start_mm, 1000) + flags["delta_mm"]
                    else:
                        endpoint = None
                    lower = frames.scaled(config.axes[axis].min_mm, 1000)
                    upper = limits[axis]
                    if homed & bit and endpoint is not None and not lower <= endpoint <= upper:
                        reject(f"{axis.upper()} 轴终点 {endpoint / 1000:g} mm 超出 {lower / 1000:g}..{upper / 1000:g} mm")
                    positions[axis] = None if endpoint is None else endpoint / 1000
                elif op == 5 and flags["param_id"] == codes.MotionParam.MAX_TRAVEL_UM:
                    limits[axis] = min(limits[axis], flags["value"])
            elif channel == Channel.GRIP:
                grip = config.grip
                _, values = frames.decode_request(action.frame)
                if command == C.GRIP_INIT:
                    homed |= codes.MASK_GRIP
                elif command == C.GRIP_SET_PARAM and flags["param_id"] == codes.GripParam.RESTORE:
                    homed &= ~codes.MASK_GRIP
                elif command in (C.GRIP_CLAMP, C.GRIP_ROTATE_ABS, C.GRIP_ROTATE_REL):
                    if not homed & codes.MASK_GRIP:
                        reject("夹爪还未初始化")
                    if command == C.GRIP_CLAMP:
                        if not grip.min_mm <= values["distance_mm"] <= grip.max_mm:
                            reject("夹持距离超出设备配置")
                        if not optional_range(values["speed_mm_s"], grip.clamp_speed_min_mm_s,
                                              grip.clamp_speed_max_mm_s):
                            reject("夹持速度超出设备配置")
                        low, high = grip.clamp_current_min_a, grip.clamp_current_max_a
                    else:
                        limit = (grip.rotation_abs_max_deg if command == C.GRIP_ROTATE_ABS
                                 else grip.rotation_rel_max_deg)
                        if abs(values["angle_deg"]) > limit or values["speed_dps"] > grip.rotation_speed_max_dps:
                            reject("旋转角度或速度超出设备配置")
                        low, high = grip.rotation_current_min_a, grip.rotation_current_max_a
                    if not optional_range(values["current_a"], low, high):
                        reject("夹爪电流超出设备配置")
    return {"homed_mask": homed, "positions": positions}
