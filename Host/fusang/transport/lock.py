import errno
import hashlib
import os
import tempfile
from pathlib import Path

from ..domain.errors import BusBusyError, TransportError


class BusLock:
    def __init__(self, path):
        self.path = Path(path)
        self._file = None

    @classmethod
    def for_bus(cls, identity):
        key = hashlib.sha256(identity.encode()).hexdigest()[:24]
        directory = Path("/tmp") if os.name != "nt" else Path(tempfile.gettempdir())
        return cls(directory / f"fusang-can-{key}.lock")

    def acquire(self):
        if self._file is not None:
            raise BusBusyError(f"锁已持有 {self.path}")
        handle = None
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            handle = self.path.open("a+b")
            # Windows can lock a byte beyond EOF, including an empty file.
            handle.seek(0)
            if os.name == "nt":
                import msvcrt
                msvcrt.locking(handle.fileno(), msvcrt.LK_NBLCK, 1)
            else:
                import fcntl
                fcntl.flock(handle.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as exc:
            if handle:
                handle.close()
            if handle and exc.errno in (errno.EACCES, errno.EAGAIN, errno.EDEADLK):
                raise BusBusyError(f"总线或状态目录已被另一进程占用 {self.path}") from exc
            raise TransportError(f"无法打开独占锁 {self.path}：{exc}") from exc
        self._file = handle
        return self

    def close(self):
        if self._file is not None:
            # Closing the handle releases the OS lock. Keep the file inode stable.
            self._file.close()
            self._file = None

    def __enter__(self):
        return self.acquire()

    def __exit__(self, *exc):
        self.close()
