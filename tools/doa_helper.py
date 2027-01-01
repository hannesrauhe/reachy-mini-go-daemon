#!/usr/bin/env python3
"""Read Direction of Arrival from the Reachy Mini's XVF3800 mic array.

Default: debounced speech events as JSON lines:
  {"event": "start", "angle": rad, "t": unix_s}  after >=3 True frames (median angle)
  {"event": "move",  "angle": rad, "t": unix_s}  median shifted >15 deg while speaking
  {"event": "stop",  "t": unix_s}                2 s after the last True frame
--raw prints one line per frame instead: {"angle": rad, "speech": bool, "t": unix_s}.
Exit codes: 3 no device, 4 device disappeared.
"""

import argparse
import json
import math
import statistics
import struct
import sys
import time
from collections import deque

import usb.core
import usb.util

try:
    from libusb_package import get_libusb1_backend as get_backend
except ImportError:
    get_backend = None

CONTROL_SUCCESS = 0
RETRY = 64
READ_TIMEOUT_MS = 1000

MIN_FRAMES = 3            # consecutive True frames before "start" (rejects claps)
HOLD_S = 2.0              # keep "speaking" this long after the last True frame
MOVE_RAD = math.radians(15)  # re-emit angle when the sliding median shifts this much
MEDIAN_WINDOW = 9

# name: (resid, cmdid, count, type)
PARAMETERS = {
    "VERSION": (48, 0, 3, "uint8"),
    "DOA_VALUE": (20, 18, 2, "uint32"),
    "DOA_VALUE_RADIANS": (20, 19, 2, "radians"),
}

# New Reachy Mini firmware first, old XMOS ids second.
DEVICE_IDS = [(0x38FB, 0x1001), (0x2886, 0x001A)]


def find_device():
    backend = get_backend() if get_backend else None
    for vid, pid in DEVICE_IDS:
        dev = usb.core.find(idVendor=vid, idProduct=pid, backend=backend)
        if dev is None:
            continue
        if (vid, pid) != DEVICE_IDS[0]:
            print("warning: old firmware, DoA needs >= 2.1.0", file=sys.stderr)
        try:
            if dev.is_kernel_driver_active(0):
                dev.detach_kernel_driver(0)
        except (NotImplementedError, usb.core.USBError):
            pass
        return dev
    return None


def length_for(count, dtype):
    if dtype in ("uint8", "char"):
        return count + 1
    return count * 4 + 1


def read(dev, name):
    resid, cmdid, count, dtype = PARAMETERS[name]
    buf_len = length_for(count, dtype)
    for _ in range(100):
        data = dev.ctrl_transfer(
            usb.util.CTRL_IN | usb.util.CTRL_TYPE_VENDOR | usb.util.CTRL_RECIPIENT_DEVICE,
            0,
            0x80 | cmdid,
            resid,
            buf_len,
            READ_TIMEOUT_MS,
        )
        if data[0] == CONTROL_SUCCESS:
            break
        if data[0] != RETRY:
            raise ValueError(f"{name}: status {data[0]}")
        time.sleep(0.01)
    else:
        raise ValueError(f"{name}: device kept retrying")

    raw = data.tobytes()[1:]
    if dtype == "uint8":
        return list(raw[:count])
    if dtype == "radians":
        return struct.unpack("<" + "f" * count, raw[: count * 4])
    words = struct.unpack("<" + "I" * count, raw[: count * 4])
    return list(words)


class SpeechTracker:
    """Turns the flickering per-frame speech flag into start/move/stop events."""

    def __init__(self, hold_s=HOLD_S):
        self.speaking = False
        self.pending = deque()
        self.recent = deque(maxlen=MEDIAN_WINDOW)
        self.last_true = 0.0
        self.reported = 0.0
        self.hold_s = hold_s

    def update(self, angle, speech, t):
        """Feed one frame; return an event dict or None."""
        if speech:
            self.last_true = t
        if not self.speaking:
            if not speech:
                self.pending.clear()
                return None
            self.pending.append(angle)
            if len(self.pending) < MIN_FRAMES:
                return None
            self.speaking = True
            self.reported = statistics.median(self.pending)
            self.recent = deque(self.pending, maxlen=MEDIAN_WINDOW)
            self.pending.clear()
            return {"event": "start", "angle": round(self.reported, 4)}
        if t - self.last_true > self.hold_s:
            self.speaking = False
            self.recent.clear()
            return {"event": "stop"}
        if speech:
            self.recent.append(angle)
            med = statistics.median(self.recent)
            if abs(med - self.reported) > MOVE_RAD:
                self.reported = med
                return {"event": "move", "angle": round(med, 4)}
        return None


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--once", action="store_true", help="one raw reading, then exit")
    ap.add_argument("--raw", action="store_true", help="per-frame output, no debounce")
    ap.add_argument("--text", action="store_true", help="human-readable output")
    ap.add_argument("--hz", type=float, default=10.0, help="poll rate (default 10)")
    ap.add_argument("--hold", type=float, default=HOLD_S, metavar="S",
                    help=f"seconds of silence before 'stop' (default {HOLD_S})")
    ap.add_argument("--read", metavar="NAME", choices=sorted(PARAMETERS),
                    help="read one parameter raw instead of the DoA loop")
    args = ap.parse_args()

    dev = find_device()
    if dev is None:
        print("no Reachy Mini audio device found", file=sys.stderr)
        sys.exit(3)

    try:
        if args.read:
            print(read(dev, args.read))
            return

        every = 1.0 / args.hz
        tracker = SpeechTracker(hold_s=args.hold)
        while True:
            start = time.monotonic()
            try:
                angle, speech = read(dev, "DOA_VALUE_RADIANS")[:2]
            except usb.core.USBError as exc:
                if exc.errno in (-4, -5, 19):  # ENODEV, ESHUTDOWN, nodev
                    raise
                continue
            speech = bool(speech)
            if args.once or args.raw:
                if args.text:
                    print(f"angle={math.degrees(angle):6.1f}deg  speech={speech}", flush=True)
                else:
                    print(json.dumps({"angle": round(float(angle), 6),
                                      "speech": speech,
                                      "t": round(time.time(), 3)}), flush=True)
            else:
                ev = tracker.update(float(angle), speech, time.time())
                if ev:
                    ev["t"] = round(time.time(), 3)
                    if args.text:
                        a = ev.get("angle")
                        print(f"{ev['event']:>5}" +
                              (f"  angle={math.degrees(a):6.1f}deg" if a is not None else ""),
                              flush=True)
                    else:
                        print(json.dumps(ev), flush=True)
            if args.once:
                return
            time.sleep(max(0.0, every - (time.monotonic() - start)))
    except usb.core.USBError as exc:
        print(f"device gone: {exc}", file=sys.stderr)
        sys.exit(4)
    except KeyboardInterrupt:
        pass
    finally:
        usb.util.dispose_resources(dev)


if __name__ == "__main__":
    main()
