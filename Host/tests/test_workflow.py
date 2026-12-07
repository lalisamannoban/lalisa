import json
import tempfile
import unittest
from pathlib import Path

from fusang.config.defaults import DEFINITIONS_DIR
from fusang.config.loader import load_config
from fusang.domain.commands import CompiledPlan, ParallelStep
from fusang.domain.errors import PreflightError, SchemaError
from fusang.services.controller import Controller
from fusang.services.preflight import check_plan
from fusang.workflow.compiler import WorkflowCompiler, compile_action
from fusang.workflow.repository import WorkflowRepository
from fusang.workflow.schema import Location, validate_definition

from .test_simulator_and_engine import eventually


class WorkflowTests(unittest.TestCase):
    def setUp(self):
        self.config = load_config()
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)

    def test_strict_schema_reports_source_and_field(self):
        path = self.root / "bad.json"
        examples = (
            ({"type": "home", "axis": "zzz"}, "$.steps[0].axis"),
            ({"type": "move_abs", "axis": "z"}, "$.steps[0].target_mm"),
            ({"type": "home", "axis": "z", "spd": 400}, "$.steps[0].spd"),
            ({"type": "home", "axis": "x", "speed_rpm": True}, "$.steps[0].speed_rpm"),
            ({"type": "grip_clamp", "distance_mm": 21}, "$.steps[0].distance_mm"),
            ({"type": "wait", "seconds": float("nan")}, "$.steps[0].seconds"),
            ({"type": "loop", "count": 0, "steps": [{"type": "wait", "seconds": 1}]}, "$.steps[0].count"),
            ({"type": "parallel", "actions": [
                {"type": "move_rel", "axis": "z", "delta_mm": 5},
                {"type": "home", "axis": "z"},
            ]}, "$.steps[0].actions[1]"),
        )
        for step, field in examples:
            with self.subTest(step=step), self.assertRaises(SchemaError) as caught:
                validate_definition({"steps": [step]}, Location(path))
            self.assertEqual(caught.exception.details, dict(file=str(path), field=field))

    def _write(self, relative, data):
        path = self.root / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(data), encoding="utf-8")

    def test_module_reference_and_paths(self):
        self._write("points.json", {"a": {"x": 10}})
        self._write("workflows/w.json", {"steps": [{"ref": "nested"}]})
        self._write("modules/nested.json", {"steps": [{"ref": "nested"}]})
        repo = WorkflowRepository(self.root)
        entry = {"id": "w", "title": "work", "workflow": "w"}
        with self.assertRaisesRegex(SchemaError, "循环引用"):
            WorkflowCompiler(repo).compile(entry)
        with self.assertRaises(SchemaError):
            repo.definition("modules", "../../outside")
        self._write("modules/nested.json", {"steps": [{"type": "move_abs", "axis": "z",
                                                     "target_mm": "point.a"}]})
        with self.assertRaisesRegex(SchemaError, r"nested.json .*target_mm"):
            WorkflowCompiler(repo).compile(entry)

    def test_parallel_channel_validated_after_substitution(self):
        self._write("points.json", {})
        self._write("workflows/w.json", {
            "params": {"axis": "z"},
            "steps": [{"type": "parallel", "actions": [
                {"type": "home", "axis": "z"}, {"type": "home", "axis": "${axis}"},
            ]}],
        })
        repo = WorkflowRepository(self.root)
        with self.assertRaisesRegex(SchemaError, r"actions\[1\].*并行通道"):
            WorkflowCompiler(repo).compile({"id": "w", "title": "work", "workflow": "w"})

    def test_preflight_forward_simulation_and_limits(self):
        def action(kind, axis, **fields):
            return compile_action(dict(type=kind, axis=axis, **fields), Location("test"))

        home = action("home", "z")
        abs_move = action("move_abs", "z", target_mm=230)
        jog = action("move_rel", "z", delta_mm=0.001)
        with self.assertRaisesRegex(PreflightError, "未回零"):
            check_plan(CompiledPlan("p", "p", (abs_move,), ""), self.config)
        with self.assertRaisesRegex(PreflightError, "230.001"):
            check_plan(CompiledPlan("p", "p", (home, abs_move, jog), ""), self.config)
        result = check_plan(CompiledPlan("p", "p", (home, abs_move), ""), self.config)
        self.assertEqual((result["homed_mask"], result["positions"]["z"]), (4, 230))
        self.assertEqual(check_plan(CompiledPlan("p", "p", (jog,), ""), self.config)["homed_mask"], 0)
        with self.assertRaisesRegex(PreflightError, "并行通道"):
            check_plan(CompiledPlan("p", "p", (ParallelStep("s", "s", (home, jog)),), ""), self.config)

    def test_precompiled_dry_run_and_loop_references(self):
        controller = Controller(self.config, backend="simulate", state_root=self.root)
        preview = controller.preview("capping_demo")
        self.assertEqual(len(preview["steps"]), 20)
        steps = [row for row in preview["steps"] if row["id"].endswith("/sync_uncap_lift")]
        self.assertEqual(len(steps), 2)
        self.assertEqual([item["frame"] for item in steps[0]["actions"]],
                         ["32 FF FF C5 68 03 20 00", "43 FF FF E3 E0 01 68 78"])
        self.assertEqual(steps[0]["type"], "parallel")
        self.assertFalse((self.root / ".simulation").exists())
        repeated = controller.preview("capping_demo", {"cycles": 2})
        self.assertEqual(len(repeated["steps"]), 38)
        self.assertNotEqual(repeated["digest"], preview["digest"])

    def test_pause_resume_and_plan_digest_mismatch(self):
        controller = Controller(self.config, backend="simulate", state_root=self.root,
                                definitions=DEFINITIONS_DIR, simulator_options={"motion_s": .06})
        self.addCleanup(controller.close)
        controller.connect()
        controller.start("capping_demo")
        eventually(lambda: controller.runtime_state.read_snapshot().get("step") == "prepare/home_z")
        controller.pause()
        eventually(lambda: controller.runtime_state.read_snapshot()["status"] == "paused")
        saved = controller.checkpoint.read_snapshot()
        self.assertGreaterEqual(saved["next_index"], 1)
        self.assertTrue(saved["resumable"])
        controller.disconnect()
        controller.connect()
        plan = controller.catalog.compile("capping_demo", {"cycles": 2})
        with self.assertRaisesRegex(PreflightError, "计划已变化"):
            controller.checkpoint.resume_index(plan)
        result = controller.start(resume=True, background=False)
        self.assertEqual(result["status"], "finished")
        self.assertIsNone(controller.checkpoint.read_snapshot())
        self.assertEqual(controller.query()["pose"]["z"]["pos_mm"], 20)
