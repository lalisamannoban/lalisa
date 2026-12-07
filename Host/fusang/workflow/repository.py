import json
from pathlib import Path

from .schema import Location, name, validate_definition, validate_manifest, validate_points


def _unique_pairs(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"重复字段 {key}")
        result[key] = value
    return result


class WorkflowRepository:
    def __init__(self, root):
        self.root = Path(root).resolve()

    def _read(self, relative, *, referenced_at=None):
        path = (self.root / relative).resolve()
        if not path.is_relative_to(self.root):
            (referenced_at or Location(path)).fail("定义路径超出定义目录")
        try:
            value = json.loads(path.read_text(encoding="utf-8-sig"), object_pairs_hook=_unique_pairs)
        except (OSError, ValueError) as exc:
            (referenced_at or Location(path)).fail(f"无法加载 {path.name}：{exc}")
        return value, Location(path)

    def points(self):
        value, location = self._read("points.json")
        return validate_points(value, location)

    def manifest(self):
        value, location = self._read("protocols/manifest.json")
        return validate_manifest(value, location)

    def definition(self, kind, key, *, referenced_at=None):
        if kind not in ("workflows", "modules"):
            raise ValueError("未知定义目录")
        name(key, referenced_at or Location(self.root / kind))
        value, location = self._read(f"{kind}/{key}.json", referenced_at=referenced_at)
        return validate_definition(value, location), location
