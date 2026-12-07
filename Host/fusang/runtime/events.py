import json
import sys
import threading
import time
from collections import deque


class JsonLineSink:
    def __init__(self, stream=None):
        self.stream = stream if stream is not None else sys.stdout
        self._lock = threading.Lock()

    def emit(self, event, **fields):
        with self._lock:
            print(json.dumps({"event": event, "time": time.time(), **fields},
                             ensure_ascii=False, allow_nan=False), file=self.stream, flush=True)


class EventLog:
    def __init__(self, capacity=400, sink=None):
        self._lock = threading.Lock()
        self._events = deque(maxlen=capacity)
        self._id = 0
        self.sink = sink

    def emit(self, event, **fields):
        with self._lock:
            self._id += 1
            self._events.append({"id": self._id, "event": event, "time": time.time(), **fields})
            if self.sink:
                self.sink.emit(event, **fields)

    def read(self, after=0):
        with self._lock:
            return [dict(event) for event in self._events if event["id"] > after]
