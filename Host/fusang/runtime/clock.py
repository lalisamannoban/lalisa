import time


class Clock:
    now = staticmethod(time.monotonic)
