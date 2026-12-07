from ..workflow.compiler import WorkflowCompiler, describe_step
from ..workflow.repository import WorkflowRepository
from ..workflow.schema import Location, name, validate_points


class Catalog:
    def __init__(self, definitions, taught_points):
        self.repository = WorkflowRepository(definitions)
        self.taught = taught_points

    def list(self):
        return self.repository.manifest()

    def points(self):
        overlay = validate_points(self.taught.read_snapshot(), Location(self.taught.path))
        return {**self.repository.points(), **overlay}

    def compile(self, key, params=None):
        manifest = self.repository.root / "protocols" / "manifest.json"
        location = Location(manifest, "$.protocols")
        name(key, location)
        for entry in self.list():
            if entry["id"] == key:
                return WorkflowCompiler(self.repository, self.points()).compile(entry, params)
        location.fail(f"没有流程 {key}")

    @staticmethod
    def describe(plan):
        return {"id": plan.id, "title": plan.title, "digest": plan.digest,
                "steps": [describe_step(step) for step in plan.steps]}
