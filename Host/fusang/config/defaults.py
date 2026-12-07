import os
from pathlib import Path

HOST_DIR = Path(__file__).resolve().parents[2]
DEFAULT_CONFIG = HOST_DIR / "config" / "device.json"
DEFINITIONS_DIR = HOST_DIR / "definitions"
STATE_DIR = HOST_DIR
DEFAULT_BACKEND = "controlcan" if os.name == "nt" else "socketcan"

# SJA1000 timing registers for ControlCAN.
CAN_TIMINGS = {
    10000: (0x31, 0x1C), 20000: (0x18, 0x1C), 50000: (0x09, 0x1C),
    100000: (0x04, 0x1C), 125000: (0x03, 0x1C), 250000: (0x01, 0x1C),
    500000: (0x00, 0x1C), 800000: (0x00, 0x16), 1000000: (0x00, 0x14),
}
