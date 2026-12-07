"""Loopback-first operator console and its JSON API."""
import argparse
import json
import logging
import sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

from ..config.loader import load_config
from ..domain.errors import BusBusyError, FusangError, SchemaError
from ..services.controller import Controller
from ..workflow.schema import Location, shape
from .cli import backend_for, connection_options

_ASSETS = {
    "/": ("panel.html", "text/html; charset=utf-8"),
    "/panel.css": ("panel.css", "text/css; charset=utf-8"),
    "/panel.js": ("panel.js", "text/javascript; charset=utf-8"),
}
_MAX_BODY = 65536


def _post(controller, path, body):
    here = Location("HTTP", path)
    if path == "/api/action":
        return controller.action(body)
    if path == "/api/connect":
        shape(body, here, optional=("backend",))
        return controller.connect(body.get("backend"))
    if path == "/api/points":
        shape(body, here, ("name",))
        return controller.teach_point(body["name"])
    if path == "/api/mode":
        shape(body, here, ("yz_only",))
        if type(body["yz_only"]) is not bool:
            here.at("yz_only").fail("yz_only 必须为布尔值")
        return controller.set_yz_only(body["yz_only"])
    if path == "/api/stop":
        shape(body, here, optional=("ch_mask",))
        return controller.stop(body.get("ch_mask", 0))
    workflow = {
        "/api/workflow/preview": controller.preview,
        "/api/workflow/preflight": controller.preflight,
        "/api/workflow/run": controller.start,
    }
    if path in workflow:
        shape(body, here, ("id",), ("params",))
        return workflow[path](body["id"], body.get("params"))
    operations = {
        "/api/disconnect": controller.disconnect, "/api/recover": controller.recover,
        "/api/workflow/pause": controller.pause,
        "/api/workflow/resume": lambda: controller.start(resume=True),
        "/api/workflow/stop": controller.stop,
    }
    shape(body, here)
    return operations[path]()


class _Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        logging.debug(fmt, *args)

    @property
    def controller(self):
        return self.server.controller

    def _write(self, code, payload, content_type):
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(payload)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Security-Policy", "default-src 'self'; frame-ancestors 'none'")
        self.end_headers()
        self.wfile.write(payload)

    def _json(self, code, value):
        self._write(code, json.dumps(value, ensure_ascii=False, allow_nan=False).encode("utf-8"),
                    "application/json; charset=utf-8")

    def _json_call(self, call):
        try:
            data = call()
        except KeyError:
            self._json(404, {"ok": False, "error": {"code": "not_found", "message": "接口不存在"}})
        except FusangError as exc:
            status = 409 if isinstance(exc, BusBusyError) else 400
            self._json(status, {"ok": False, "error": exc.as_dict()})
        except Exception:
            logging.exception("Web API failed")
            self._json(500, {"ok": False, "error": {"code": "internal", "message": "上位机内部错误"}})
        else:
            self._json(200, {"ok": True, "data": data})

    def _host_allowed(self):
        address = self.server.server_address[0]
        if address != "127.0.0.1":
            return True
        host = self.headers.get("Host", "").split(":", 1)[0].lower()
        if host in ("127.0.0.1", "localhost"):
            return True
        self._json(403, {"ok": False, "error": {"code": "host", "message": "无效的本机访问地址"}})
        return False

    def do_GET(self):
        if not self._host_allowed():
            return
        url = urlsplit(self.path)
        if url.path in _ASSETS:
            name, content_type = _ASSETS[url.path]
            self._write(200, Path(__file__).with_name(name).read_bytes(), content_type)
            return
        query = parse_qs(url.query)
        controller = self.controller

        def events():
            try:
                after = int(query.get("after", ["0"])[0])
            except ValueError as exc:
                raise SchemaError("after 必须是整数") from exc
            return controller.events.read(after)

        calls = {
            "/api/status": lambda: controller.status(live=query.get("live") == ["1"]),
            "/api/version": controller.version,
            "/api/catalog": lambda: {"protocols": controller.catalog.list(),
                                     "points": controller.catalog.points()},
            "/api/events": events,
        }
        self._json_call(lambda: calls[url.path]())

    def do_POST(self):
        if not self._host_allowed():
            return
        origin = self.headers.get("Origin")
        if origin and origin != f"http://{self.headers.get('Host')}":
            self._json(403, {"ok": False, "error": {"code": "origin", "message": "请求来源无效"}})
            return
        self._json_call(lambda: _post(self.controller, urlsplit(self.path).path, self._body()))

    def _body(self):
        if self.headers.get_content_type() != "application/json":
            raise SchemaError("请求 Content-Type 必须为 application/json")
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= _MAX_BODY:
                raise ValueError("JSON 请求长度无效")
            value = json.loads(self.rfile.read(length))
        except (ValueError, UnicodeError, RecursionError) as exc:
            raise SchemaError(f"无效 JSON 请求：{exc}") from exc
        if not isinstance(value, dict):
            raise SchemaError("JSON 请求必须为对象")
        return value


def serve(controller, host="127.0.0.1", port=8765):
    server = ThreadingHTTPServer((host, port), _Handler)
    server.controller = controller
    return server


def main(argv=None):
    parser = argparse.ArgumentParser(description="扶桑拧盖机械臂 Web 控制台")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--yz-only", action="store_true",
                        help="仅调试 Y/Z 轴：跳过 X 与夹爪轮询，单轴异常不锁整机")
    connection_options(parser)
    args = parser.parse_args(argv)
    controller = None
    try:
        controller = Controller(load_config(args.config), backend=backend_for(args),
                                yz_only=args.yz_only)
        controller.repair_state()
        with serve(controller, args.host, args.port) as server:
            print(f"扶桑控制台 http://{args.host}:{server.server_port}", flush=True)
            server.serve_forever()
    except KeyboardInterrupt:
        return 0
    except (FusangError, OSError) as exc:
        print(str(exc), file=sys.stderr)
        return 1
    finally:
        if controller is not None:
            controller.close()
