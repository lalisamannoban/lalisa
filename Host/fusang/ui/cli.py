import argparse
import json
import sys

from ..config.defaults import DEFAULT_BACKEND
from ..config.loader import load_config
from ..domain.errors import FusangError
from ..runtime.events import EventLog, JsonLineSink
from ..services.controller import BACKENDS, Controller


def connection_options(parser):
    selection = parser.add_mutually_exclusive_group()
    selection.add_argument("--simulate", action="store_true", help="使用双板离线仿真")
    selection.add_argument("--backend", choices=BACKENDS, default=DEFAULT_BACKEND)
    parser.add_argument("--config", help="设备 JSON 文件")


def backend_for(args):
    return "simulate" if args.simulate else args.backend


def _parser():
    parser = argparse.ArgumentParser(description="扶桑拧盖机械臂 V5 上位机")
    connection_options(parser)
    parser.add_argument("--json-events", action="store_true", help="标准输出使用 JSON Lines")
    commands = parser.add_subparsers(dest="command", required=True)
    for command in ("query", "version", "list", "state", "forget", "recover", "resume"):
        commands.add_parser(command)
    for command in ("home", "move", "jog", "set-zero", "pos", "enable", "get-motion", "set-motion"):
        item = commands.add_parser(command)
        item.add_argument("axis", choices=("x", "y", "z"), type=str.lower)
        if command in ("home", "move", "jog"):
            item.add_argument("--speed-rpm", type=int, default=0)
        if command == "home":
            item.add_argument("--mode", choices=(0, 1), type=int, default=0, help="0 传感器，1 驱动")
        elif command in ("move", "jog"):
            item.add_argument("target_mm" if command == "move" else "delta_mm", type=float)
            item.add_argument("--allow-switch-exit", action="store_true")
        elif command == "enable":
            item.add_argument("action", type=int, choices=(0, 1, 2))
        elif command in ("get-motion", "set-motion"):
            item.add_argument("param_id", type=int)
            if command == "set-motion":
                item.add_argument("value", type=int)
                item.add_argument("--save-eeprom", action="store_true")

    grip = commands.add_parser("grip").add_subparsers(dest="operation", required=True)
    for command in ("init", "state", "angle", "clamp", "rotate-abs", "rotate-rel", "set-param", "get-param"):
        item = grip.add_parser(command)
        if command == "clamp":
            item.add_argument("distance_mm", type=float)
            item.add_argument("--speed-mm-s", type=float, default=0)
        elif command.startswith("rotate-"):
            item.add_argument("angle_deg", type=float)
            item.add_argument("--speed-dps", type=float, default=0)
        elif command.endswith("-param"):
            item.add_argument("param_id", type=int)
            if command == "set-param":
                item.add_argument("value", type=int)
        if command == "clamp" or command.startswith("rotate-"):
            item.add_argument("--current-a", type=float, default=0)

    led = commands.add_parser("led")
    for key in ("r", "g", "b"):
        led.add_argument(key, type=int)
    led.add_argument("--index", type=int)
    stop = commands.add_parser("stop")
    stop.add_argument("--ch-mask", type=lambda value: int(value, 0), default=0)
    teach = commands.add_parser("teach")
    teach.add_argument("name")
    run = commands.add_parser("run")
    run.add_argument("workflow")
    mode = run.add_mutually_exclusive_group()
    mode.add_argument("--dry-run", action="store_true")
    mode.add_argument("--preflight", action="store_true")
    run.add_argument("--yes", action="store_true", help="确认实机执行")
    run.add_argument("--params", type=json.loads, help="工艺参数 JSON 对象")
    return parser


def _command(controller, args):
    command = args.command
    if command == "list":
        return controller.catalog.list()
    if command == "state":
        controller.repair_state()
        return controller.status()
    if command == "forget":
        controller.forget()
        return {"cleared": True}
    if command == "run" and args.dry_run:
        return controller.preview(args.workflow, args.params)
    if command == "run" and not (args.preflight or args.yes or backend_for(args) == "simulate"):
        raise FusangError("实机执行工艺需要 --yes")
    controller.connect()
    if command in ("query", "version", "recover"):
        return getattr(controller, command)()
    if command == "stop":
        return controller.stop(args.ch_mask)
    if command == "teach":
        return controller.teach_point(args.name)
    if command == "run":
        if args.preflight:
            return controller.preflight(args.workflow, args.params)
        return controller.start(args.workflow, args.params, background=False)
    if command == "resume":
        return controller.start(resume=True, background=False)
    if command == "led":
        return controller.action({"type": "led_set", "r": args.r, "g": args.g, "b": args.b,
                                  "mode": int(args.index is not None), "index": args.index or 0})
    values = vars(args).copy()
    for key in ("simulate", "backend", "config", "json_events", "command", "operation"):
        values.pop(key, None)
    if command == "grip":
        op = {"state": "get_state", "angle": "get_angle"}.get(args.operation, args.operation)
        values["type"] = "grip_" + op.replace("-", "_")
    else:
        operation = {"move": "move_abs", "jog": "move_rel", "pos": "get_pos"}
        values["type"] = operation.get(command, command.replace("-", "_"))
        if "allow_switch_exit" in values:
            values["flags"] = int(values.pop("allow_switch_exit"))
        if "save_eeprom" in values:
            values["save_eeprom"] = int(values["save_eeprom"])
    return controller.action(values)


def main(argv=None):
    args = _parser().parse_args(argv)
    sink = JsonLineSink() if args.json_events else None
    controller = None
    try:
        controller = Controller(load_config(args.config), backend=backend_for(args), events=EventLog(sink=sink))
        result = _command(controller, args)
        if sink:
            sink.emit("result", data=result)
        else:
            print(json.dumps(result, ensure_ascii=False, indent=2))
        return 0
    except (FusangError, OSError) as exc:
        details = exc.as_dict() if isinstance(exc, FusangError) else {"message": str(exc)}
        if sink:
            sink.emit("command_error", **details)
        else:
            print(details["message"], file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130
    finally:
        if controller is not None:
            controller.close()
