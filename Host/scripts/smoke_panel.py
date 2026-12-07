"""Run a real HTTP server with the dual-board simulator and drive an operator flow."""
import json
import sys
import tempfile
import threading
import time
from pathlib import Path
from urllib.error import HTTPError
from urllib.request import ProxyHandler, Request, build_opener

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from fusang.config.loader import load_config
from fusang.services.controller import Controller
from fusang.ui.panel import serve


class PanelClient:
    def __init__(self, base):
        self.base = base
        self.opener = build_opener(ProxyHandler({}))

    def request(self, path, body=None):
        data = None if body is None else json.dumps(body).encode("utf-8")
        headers = {} if data is None else {"Content-Type": "application/json"}
        request = Request(self.base + path, data=data, headers=headers)
        try:
            response = self.opener.open(request, timeout=5)
        except HTTPError as exc:
            response = exc
        with response:
            return response.status, response.read()

    def call(self, path, body=None):
        code, data = self.request("/api/" + path, body)
        parsed = json.loads(data)
        if code != 200 or not parsed["ok"]:
            raise RuntimeError(parsed["error"]["message"])
        return parsed["data"]

    def action(self, kind, **fields):
        return self.call("action", {"type": kind, **fields})

    def wait_for(self, state, timeout=8, *, at_least=0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            status = self.call("status")["runtime"]
            if status["status"] == state and status.get("next_index", 0) >= at_least:
                return status
            if status["status"] == "error":
                raise RuntimeError(status["error"]["message"])
            time.sleep(0.025)
        raise RuntimeError(f"Timed out waiting for {state}, last state {status}")


def run_smoke(client):
    response, data = client.request("/")
    assert response == 200 and "急停 STOP".encode("utf-8") in data
    assert client.call("connect", {"backend": "simulate"})["master_online"]
    assert client.call("status")["slave_online"]
    assert client.call("version")["version"] == 2
    assert client.action("move_rel", axis="x", delta_mm=1.25)["pos_mm"] == 1.25
    for axis in ("x", "y", "z"):
        assert client.action("home", axis=axis)["homed"]
    assert client.action("move_abs", axis="z", target_mm=22.5)["pos_mm"] == 22.5
    assert client.action("grip_init")["init_state"] == 5
    assert client.action("grip_clamp", distance_mm=10, speed_mm_s=10, current_a=.3)["distance_mm"] == 10
    assert client.action("grip_rotate_abs", angle_deg=30, speed_dps=120, current_a=1.1)["angle_deg"] == 30
    assert client.action("grip_rotate_rel", angle_deg=-10)["angle_deg"] == 20
    assert client.action("led_set", r=255, g=20, b=10)["r"] == 85
    assert client.call("points", {"name": "smoke_taught"})["z"] == 22.5
    assert "smoke_taught" in client.call("catalog")["points"]

    request = {"id": "capping_demo"}
    plan = client.call("workflow/preview", request)
    assert len(plan["steps"]) == 20
    assert sum(step["type"] == "parallel" for step in plan["steps"]) == 7
    assert client.call("workflow/preflight", request)["homed_mask"] == 15
    client.call("workflow/run", request)
    client.wait_for("running", at_least=1)
    client.call("workflow/pause", {})
    assert client.wait_for("paused")["next_index"] > 0
    client.call("workflow/resume", {})
    assert client.wait_for("finished")["next_index"] == 20
    assert client.call("status")["pose"]["z"]["pos_mm"] == 20
    assert any(item["event"] == "finished" for item in client.call("events"))
    assert client.call("stop", {})["state"] == 3
    assert client.call("recover", {})["state"] == 0
    assert client.call("status")["device"]["homed_mask"] == 15
    assert not client.call("disconnect", {})["connected"]


def main():
    with tempfile.TemporaryDirectory(prefix="fusang-panel-") as folder:
        controller = Controller(load_config(), backend="simulate", state_root=folder,
                                simulator_options={"motion_s": .08})
        with serve(controller, port=0) as http:
            serving = threading.Thread(target=http.serve_forever, daemon=True)
            serving.start()
            try:
                run_smoke(PanelClient(f"http://127.0.0.1:{http.server_port}"))
            finally:
                http.shutdown()
                serving.join()
                controller.close()
    print("PASS Web HTTP smoke: dual-board simulation, 20-step workflow, pause/resume, STOP/RECOVER")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
