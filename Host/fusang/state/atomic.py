import errno
import json
import os
import tempfile
import time
from pathlib import Path

from ..domain.errors import FusangError


_ATTEMPTS = 7


def _sharing_conflict(exc):
    return (getattr(exc, "winerror", None) in (5, 32, 33) or
            (os.name == "nt" and exc.errno == errno.EACCES))


def read_json(path, default=None):
    path = Path(path)
    for attempt in range(_ATTEMPTS):
        try:
            with path.open(encoding="utf-8") as stream:
                return json.load(stream)
        except FileNotFoundError:
            return default
        except OSError as exc:
            if attempt == _ATTEMPTS - 1 or not _sharing_conflict(exc):
                raise FusangError(f"无法读取状态 {path}：{exc}", file=str(path)) from exc
            time.sleep(0.01 * 2**attempt)
        except ValueError as exc:
            raise FusangError(f"无法读取状态 {path}：{exc}", file=str(path)) from exc


def atomic_write_json(path, data):
    path = Path(path)
    temp = None
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", prefix=f".{path.name}.",
                                         suffix=".tmp", dir=path.parent, delete=False) as stream:
            temp = Path(stream.name)
            json.dump(data, stream, ensure_ascii=False, indent=2, allow_nan=False)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        for attempt in range(_ATTEMPTS):
            try:
                os.replace(temp, path)
            except OSError as exc:
                if attempt == _ATTEMPTS - 1 or not _sharing_conflict(exc):
                    raise
                time.sleep(0.01 * 2**attempt)
            else:
                temp = None
                return
    except (OSError, ValueError) as exc:
        raise FusangError(f"无法保存状态 {path}：{exc}", file=str(path)) from exc
    finally:
        if temp is not None:
            temp.unlink(missing_ok=True)
