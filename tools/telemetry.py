"""Print live Mercury Bench telemetry or generate a synthetic flight profile."""

import argparse
from itertools import islice
import json
import math
import sys
import time

import serial


SCALARS = ("pressure_hpa", "temperature_c", "relative_altitude_m")
VECTORS = ("accel_g", "gyro_dps")
BAUD_RATE = 115200
MAX_LINE_BYTES = 512
STREAM_TIMEOUT_S = 5


def simulated_samples(*, realtime=True):
    """Generate IMU and pressure samples for a smooth 3D path and rest."""
    period_s = 0.1
    start = time.monotonic()
    for index in range(161):
        t = index * period_s
        if realtime:
            time.sleep(max(0, start + t - time.monotonic()))
        phase = max(0.0, min(1.0, (t - 2.0) / 12.0))
        # Differentiate the synthetic positions in seconds to obtain acceleration.
        p, q = phase, 1.0 - phase
        motion = 64 * (p * q) ** 3
        motion_rate = 192 * (p * q) ** 2 * (q - p) / 12
        motion_accel = 384 * p * q * ((q - p) ** 2 - p * q) / 12**2
        progress = p**3 * (10 + p * (-15 + 6 * p))
        progress_rate = 30 * (p * q) ** 2 / 12
        progress_accel = 60 * p * q * (q - p) / 12**2
        altitude = 30.0 * motion
        pressure = 1013.25 * (1.0 - altitude / 44330.0) ** (1.0 / 0.1903)
        pitch = math.radians(22.0 * motion)
        yaw = math.radians(55.0 * motion)
        ax = 18 * progress_accel / 9.80665
        ay = 16 * (progress_rate**2 + progress * progress_accel) / 9.80665
        az = 1 + 30 * motion_accel / 9.80665
        # Apply the inverse of world yaw then board pitch, and undo the default mounting.
        bx = math.cos(yaw) * ax + math.sin(yaw) * ay
        side = -math.sin(yaw) * ax + math.cos(yaw) * ay
        by = math.cos(pitch) * side + math.sin(pitch) * az
        bz = -math.sin(pitch) * side + math.cos(pitch) * az
        accel = [-by, -bx, -bz]
        yaw_rate = 55 * motion_rate
        gyro = [-yaw_rate * math.sin(pitch), -22 * motion_rate, -yaw_rate * math.cos(pitch)]
        yield {
            "schema": 1,
            "source": "simulation",
            "t_ms": index * 100,
            "pressure_hpa": round(pressure, 4),
            "temperature_c": 22.0,
            "relative_altitude_m": round(altitude, 4),
            "accel_g": [round(value, 4) for value in accel],
            "gyro_dps": [round(value, 4) for value in gyro],
        }


def finite_number(value):
    return type(value) in (int, float) and -1e9 < value < 1e9


def decode_sample(line):
    try:
        sample = json.loads(line)
    except ValueError:
        return None

    if not isinstance(sample, dict) or sample.get("source") != "bench":
        return None
    timestamp = sample.get("t_ms")
    if sample.get("schema") != 1 or type(timestamp) is not int or not 0 <= timestamp < 2**32:
        return None

    for name in SCALARS:
        if name not in sample or sample[name] is not None and not finite_number(sample[name]):
            return None
    for name in VECTORS:
        if name not in sample:
            return None
        vector = sample[name]
        if vector is not None and (
            not isinstance(vector, list) or len(vector) != 3 or not all(map(finite_number, vector))
        ):
            return None
    result = {name: sample[name] for name in ("schema", "source", "t_ms", *SCALARS, *VECTORS)}
    for capability in ("servo_gp6", "servo_live", "servo_tracking"):
        if sample.get(capability) is True:
            result[capability] = True
    return result


def live_samples(port, stop=None, send_pending=None, receive_reply=None):
    connection = serial.Serial(baudrate=BAUD_RATE, timeout=0.25, write_timeout=0.25, exclusive=True)
    connection.port = port
    connection.dtr = False
    connection.rts = False
    with connection:
        deadline = time.monotonic() + STREAM_TIMEOUT_S
        pending_line = bytearray()
        overlong = False
        while time.monotonic() < deadline:
            if stop is not None and stop.is_set():
                return
            if send_pending is not None:
                send_pending(connection)
            chunk = connection.read_until(b"\n", size=MAX_LINE_BYTES)
            if not overlong and len(pending_line) + len(chunk) <= MAX_LINE_BYTES:
                pending_line.extend(chunk)
            else:
                overlong = True
            if not chunk.endswith(b"\n"):
                continue
            line = bytes(pending_line) if not overlong else b""
            pending_line.clear()
            overlong = False
            if not line:
                continue
            sample = decode_sample(line)
            if sample is not None:
                deadline = time.monotonic() + STREAM_TIMEOUT_S
                yield sample
            elif receive_reply is not None:
                receive_reply(line)
        raise TimeoutError(f"no bench telemetry received from {port} for {STREAM_TIMEOUT_S} seconds")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group(required=True)
    modes.add_argument("--simulate", action="store_true", help="play a 16-second synthetic profile")
    modes.add_argument("--port", help="read the bench sketch's USB serial device")
    parser.add_argument("--count", type=int, help="stop after this many samples")
    args = parser.parse_args()
    if args.count is not None and args.count < 1:
        parser.error("--count must be at least 1")

    samples = simulated_samples() if args.simulate else live_samples(args.port)
    try:
        for sample in islice(samples, args.count):
            print(json.dumps(sample, allow_nan=False, separators=(",", ":")), flush=True)
    except OSError as error:
        print(f"Mercury telemetry: {error}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130
    finally:
        samples.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
