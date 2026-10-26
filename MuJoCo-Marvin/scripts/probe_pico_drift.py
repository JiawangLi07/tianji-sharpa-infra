#!/usr/bin/env python3
"""PICO stream drift probe — single PXREA subscription capturing every JSON stream.

Subscribes once via the vendor JSON callback (same channel the teleop uses, so
do NOT run this while teleop is active: the PXREA service allows one consumer
and a new subscriber kicks the old one).

Logs every packet's stream keys (Body / Motion / anything else the headset
sends) plus full joint poses, then prints per-joint drift statistics. Use it
to localize where drift enters the pipeline:

  Body wrist drifts but Motion tracker raw pose is stable
      -> drift is introduced by the headset full-body fusion (e.g. lost
         hand tracking), not by the tracker hardware.
  Motion tracker raw pose drifts on its own
      -> tracker-level problem (optical occlusion of the tracker, magnetic
         interference near the IMU, ...).

Usage:
  PICO_SDK_DIR=<sdk dir> LD_LIBRARY_PATH=<sdk>:<pc-service> \
      python probe_pico_drift.py --duration 60 --label noglove
"""

import argparse
import ctypes
import json
from pathlib import Path
import time

import numpy as np

EVENT_DATA = 1 << 25
EVENT_CONNECT = 1 << 2
EVENT_DISCONNECT = (1 << 3, 1 << 5)
ARM_JOINTS = {"left_elbow": 18, "right_elbow": 19, "left_wrist": 20, "right_wrist": 21}


class _StateJson(ctypes.Structure):
    _fields_ = [("devID", ctypes.c_char * 32), ("stateJson", ctypes.c_char * 16352)]


def _joint_poses(value):
    """Extract list-of-7-float poses from a {'joints': [...]} payload."""
    joints = value.get("joints", []) if isinstance(value, dict) else []
    poses = []
    for joint in joints:
        try:
            p = joint["p"]
            pose = [float(v) for v in (p.split(",") if isinstance(p, str) else p)]
        except (TypeError, ValueError, KeyError):
            pose = []
        poses.append(pose if len(pose) == 7 else None)
    return poses


def _stats(records, key):
    """Position drift stats for each joint index of stream `key`."""
    series = {}
    for rec in records:
        poses = rec["streams"].get(key)
        if not poses:
            continue
        for index, pose in enumerate(poses):
            if pose is not None:
                series.setdefault(index, []).append((rec["t"], pose))
    out = {}
    for index, samples in sorted(series.items()):
        pos = np.array([s[1][:3] for s in samples])
        drift = float(np.linalg.norm(pos[-1] - pos[0]))
        span = np.ptp(pos, axis=0)
        std = np.std(pos, axis=0)
        out[index] = {
            "samples": len(samples),
            "hz": round((len(samples) - 1) / (samples[-1][0] - samples[0][0]), 1)
            if len(samples) > 1 and samples[-1][0] > samples[0][0] else 0.0,
            "drift_m": round(drift, 4),
            "span_m": [round(float(v), 4) for v in span],
            "std_mm": [round(float(v) * 1000, 2) for v in std],
        }
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--duration", type=float, default=60.0)
    parser.add_argument("--label", default="run")
    parser.add_argument("--out", default=None)
    args = parser.parse_args()

    import os
    sdk_dir = Path(os.environ.get("PICO_SDK_DIR", "vendor"))
    library = sdk_dir / "libPXREARobotSDK.so"
    if not library.is_file():
        raise SystemExit(f"SDK library not found: {library} (set PICO_SDK_DIR)")

    callback_type = ctypes.CFUNCTYPE(None, ctypes.c_void_p, ctypes.c_int,
                                     ctypes.c_int, ctypes.c_void_p)
    records = []
    keyset_counts = {}
    state = {"connected": False, "schema_dumped": False, "packets": 0}
    started = time.monotonic()

    def on_event(_ctx, event, _status, payload):
        if event in (EVENT_CONNECT, *EVENT_DISCONNECT):
            state["connected"] = event == EVENT_CONNECT
            return
        if event != EVENT_DATA or not payload:
            return
        now = time.monotonic() - started
        try:
            message = ctypes.cast(payload, ctypes.POINTER(_StateJson)).contents
            wrapper = json.loads(bytes(message.stateJson).decode("utf-8"))
            value = wrapper.get("value", wrapper)
            if isinstance(value, str):
                value = json.loads(value)
            if not isinstance(value, dict):
                return
            if not state["schema_dumped"]:
                schema = {k: (list(v.keys()) if isinstance(v, dict) else type(v).__name__)
                          for k, v in value.items()}
                print(f"[schema] top-level keys: {json.dumps(schema)}", flush=True)
                state["schema"] = schema
                state["schema_dumped"] = True
            keyset = tuple(sorted(value.keys()))
            keyset_counts[keyset] = keyset_counts.get(keyset, 0) + 1
            streams = {}
            for key, sub in value.items():
                if isinstance(sub, dict) and "joints" in sub:
                    streams[key] = _joint_poses(sub)
            state["packets"] += 1
            records.append({"t": round(now, 4), "streams": streams})
        except Exception as exc:  # never unwind through the native callback
            records.append({"t": round(now, 4), "streams": {}, "error": str(exc)})

    callback_ref = callback_type(on_event)
    sdk = ctypes.CDLL(str(library))
    sdk.PXREAInit.argtypes = [ctypes.c_void_p, callback_type, ctypes.c_uint]
    sdk.PXREAInit.restype = ctypes.c_int
    result = sdk.PXREAInit(None, callback_ref, 0xFFFFFFFF)
    if result != 0:
        raise SystemExit(f"PXREAInit failed: {result}")
    print(f"PXREA subscribed; recording {args.duration}s as '{args.label}' — "
          "keep the headset sending.", flush=True)

    try:
        deadline = started + args.duration
        last_report = 0.0
        while time.monotonic() < deadline:
            time.sleep(0.5)
            now = time.monotonic() - started
            if now - last_report >= 5.0:
                last_report = now
                latest = records[-1]["streams"] if records else {}
                wrist = None
                body = latest.get("Body")
                if body and len(body) > 21 and body[21]:
                    wrist = [round(v, 3) for v in body[21][:3]]
                keys = {k: len(v) for k, v in latest.items()}
                print(f"  t={now:5.1f}s packets={state['packets']} streams={keys} "
                      f"right_wrist_pos={wrist}", flush=True)
    except KeyboardInterrupt:
        print("interrupted, analyzing what we have", flush=True)
    finally:
        sdk.PXREADeinit()

    out = Path(args.out or f"/tmp/pico-drift-{args.label}-{time.strftime('%H%M%S')}.jsonl")
    with out.open("w", encoding="utf-8") as stream:
        for rec in records:
            stream.write(json.dumps(rec) + "\n")

    print(f"\n=== summary '{args.label}' ({len(records)} packets) -> {out}")
    print("key-set variants:")
    for keyset, count in sorted(keyset_counts.items(), key=lambda kv: -kv[1]):
        print(f"  {count:6d} x {', '.join(keyset)}")
    for key in sorted({k for r in records for k in r["streams"]}):
        stats = _stats(records, key)
        print(f"\nstream '{key}': {len(stats)} joints")
        for index, s in stats.items():
            name = next((n for n, i in ARM_JOINTS.items() if i == index), None)
            tag = f"  <- {name}" if key == "Body" and name else ""
            print(f"  joint {index:2d}: {s['samples']:5d} samples @{s['hz']:5.1f}Hz "
                  f"drift={s['drift_m'] * 1000:7.1f}mm span={s['span_m']} std_mm={s['std_mm']}{tag}")


if __name__ == "__main__":
    main()
