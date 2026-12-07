#!/usr/bin/env python3
"""Export an INAV MicoVIO telemetry log to one CSV per MAVLink message type."""

import argparse
from collections import Counter
from contextlib import ExitStack
import csv
from pathlib import Path
import math
import struct
import sys


# Fields in MAVLink wire order. Arrays are expanded into numbered CSV columns.
MESSAGES = {
    132: (
        "DISTANCE_SENSOR", 85, struct.Struct("<I3H4B6fB"),
        ["time_boot_ms", "min_distance", "max_distance", "current_distance",
         "type", "id", "orientation", "covariance", "horizontal_fov", "vertical_fov",
         *[f"quaternion[{i}]" for i in range(4)], "signal_quality"],
    ),
    331: (
        "ODOMETRY", 91, struct.Struct("<Q55f4Bb"),
        ["time_usec", "x", "y", "z", *[f"q[{i}]" for i in range(4)],
         "vx", "vy", "vz", "rollspeed", "pitchspeed", "yawspeed",
         *[f"pose_covariance[{i}]" for i in range(21)],
         *[f"velocity_covariance[{i}]" for i in range(21)],
         "frame_id", "child_frame_id", "reset_counter", "estimator_type", "quality"],
    ),
}


def checksum(data, extra):
    crc = 0xffff
    for byte in data + bytes([extra]):
        tmp = byte ^ (crc & 0xff)
        tmp ^= (tmp << 4) & 0xff
        crc = (crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)
    return crc


def packets(stream):
    while True:
        offset = stream.tell()
        prefix = stream.read(9)  # big-endian FC timestamp and MAVLink start byte
        if not prefix:
            return
        if len(prefix) < 9:
            raise ValueError(f"truncated record header at byte {offset}")
        stamp = int.from_bytes(prefix[:8], "big")
        magic = prefix[8]
        if magic not in (0xfd, 0xfe):
            raise ValueError(f"unsupported MAVLink frame at byte {offset}")
        version2 = magic == 0xfd
        header_size = 9 if version2 else 5
        header = stream.read(header_size)
        if len(header) != header_size:
            raise ValueError(f"truncated MAVLink header at byte {offset}")
        if version2 and header[1] & ~1:
            raise ValueError(f"unsupported MAVLink incompatibility flags at byte {offset}")
        length = header[0]
        trailer_size = 2 + (13 if version2 and header[1] & 1 else 0)
        body = stream.read(length + trailer_size)
        if len(body) < length + trailer_size:
            raise ValueError(f"truncated record body at byte {offset}")
        yield offset, stamp, header, body[:length], body[length:]


# Each STATUSTEXT contains one group of counters since this recording started.
GROUPS = {
    "B": ("rx_bytes", "ring_lost_bytes", "parse_errors", "estimated_seq_gaps"),
    "F": ("valid_frames", "distance_frames", "odometry_frames"),
    "Q": ("record_offers", "written_frames", "queue_overflows", "abandoned_frames"),
    "S": ("blackbox_dropped_bytes", "peak_packets", "io_errors", "log_number"),
    "END": ("end_log_number",),
}
DIAG_FIELDS = [field for group in GROUPS.values() for field in group]


def horizontal(values):
    """Local FRD axes relative to the module origin. They need not point north/east."""
    time_us, px, py, _, w, x, y, z, vx, vy, vz = values[:11]
    frame, child, reset, _, quality = values[-5:]
    result = [None] * 5
    norm = w*w + x*x + y*y + z*z
    if frame == 20 and 0 < quality <= 100:
        if math.isfinite(px) and math.isfinite(py):
            result[:2] = (100*px, 100*py)
        if 0.81 <= norm <= 1.21:
            k = 2 / norm
            xx, yx = 1 - k*(y*y + z*z), k*(x*y + w*z)
            if xx*xx + yx*yx >= 1e-6:
                result[2] = math.degrees(math.atan2(yx, xx))
            if child == 12 and all(math.isfinite(v) for v in (vx, vy, vz)):
                result[3] = 100*(xx*vx + k*(x*y-w*z)*vy + k*(x*z+w*y)*vz)
                result[4] = 100*(yx*vx + (1-k*(x*x+z*z))*vy + k*(y*z-w*x)*vz)
    return [time_us, frame, child, reset, quality, *result]


def convert(path, directory):
    directory.mkdir(parents=True, exist_ok=True)
    counts = Counter()
    diagnostics = {}
    errors = 0
    ended = False
    last_stamp = None
    with path.open("rb") as stream, ExitStack() as files:
        def new_csv(name, fields):
            out = files.enter_context((directory / f"{path.stem}.{name}.csv").open("w", newline=""))
            writer = csv.writer(out)
            writer.writerow(fields)
            return writer

        common = ["fc_time_us", "sysid", "compid", "seq"]
        writers = {mid: new_csv(name, common + fields) for mid, (name, _, _, fields) in MESSAGES.items()}
        local = new_csv("HORIZONTAL", common + ["sensor_us", "frame_id", "child_frame_id", "reset_counter",
                        "quality", "x_cm", "y_cm", "yaw_deg", "vx_local_cm_s", "vy_local_cm_s"])
        diag = new_csv("DIAGNOSTICS", ["fc_time_us", *DIAG_FIELDS])
        try:
            for offset, stamp, header, payload, trailer in packets(stream):
                v2 = len(header) == 9
                mid = int.from_bytes(header[6:9], "little") if v2 else header[4]
                seq, sysid, compid = header[3:6] if v2 else header[1:4]
                status = v2 and (mid,sysid,compid) == (253,1,155)
                if mid not in MESSAGES and not status:
                    continue
                crc_extra = 83 if status else MESSAGES[mid][1]
                if checksum(header + payload, crc_extra) != int.from_bytes(trailer[:2], "little"):
                    errors += 1
                    continue
                if ended:
                    raise ValueError(f"data after the closing summary at byte {offset}")
                if status:
                    words = payload[1:51].split(b"\0", 1)[0].decode("ascii", errors="replace").split()
                    if words[:1] != ["MV2"]:
                        continue
                    if len(words) < 2 or words[1] not in GROUPS:
                        raise ValueError(f"invalid diagnostic at byte {offset}")
                    fields = GROUPS[words[1]]
                    if len(words[2:]) != len(fields) or not all(word.isdecimal() for word in words[2:]):
                        raise ValueError(f"invalid counters at byte {offset}")
                    if stamp != last_stamp:
                        if diagnostics:
                            diag.writerow([last_stamp, *[diagnostics.get(f) for f in DIAG_FIELDS]])
                        diagnostics = {}
                        last_stamp = stamp
                    diagnostics.update(zip(fields, map(int, words[2:])))
                    ended = words[1] == "END"
                else:
                    if not payload or (not v2 and (mid != 132 or len(payload) != 14)):
                        raise ValueError(f"invalid sensor payload at byte {offset}")
                    layout = MESSAGES[mid][2]
                    values = layout.unpack(payload[:layout.size].ljust(layout.size, b"\0"))
                    info = [stamp, sysid, compid, seq]
                    writers[mid].writerow(info + list(values))
                    if mid == 331:
                        local.writerow(info + horizontal(values))
                    counts[mid] += 1
        except ValueError as exc:
            print(exc, file=sys.stderr)
            errors += 1
        if diagnostics:
            diag.writerow([last_stamp, *[diagnostics.get(f) for f in DIAG_FIELDS]])

    print(f"DISTANCE_SENSOR={counts[132]} ODOMETRY={counts[331]} file_errors={errors}")
    if not ended or not all(f in diagnostics for f in DIAG_FIELDS):
        print("Closing INAV diagnostic summary missing or incomplete. Complete sensor records were exported.")
        return False
    print(" ".join(f"{key}={diagnostics[key]}" for key in DIAG_FIELDS))
    written = diagnostics["written_frames"]
    complete = (diagnostics["end_log_number"] == diagnostics["log_number"]
                and diagnostics["distance_frames"] + diagnostics["odometry_frames"] == diagnostics["record_offers"]
                and diagnostics["valid_frames"] >= diagnostics["record_offers"]
                and written == sum(counts.values())
                and written + diagnostics["queue_overflows"] + diagnostics["abandoned_frames"] == diagnostics["record_offers"])
    if not (diagnostics["queue_overflows"] or diagnostics["abandoned_frames"]):
        complete = complete and counts[132] == diagnostics["distance_frames"] and counts[331] == diagnostics["odometry_frames"]
    if not complete:
        print("Closing counters do not match this file.", file=sys.stderr)
    return complete and bool(sum(counts.values())) and not (errors or diagnostics["io_errors"]
            or diagnostics["queue_overflows"] or diagnostics["abandoned_frames"] or diagnostics["ring_lost_bytes"]
            or diagnostics["parse_errors"] or diagnostics["blackbox_dropped_bytes"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("tlog", type=Path)
    parser.add_argument("-o", "--output-dir", type=Path, help="CSV directory (default: next to input)")
    args = parser.parse_args()
    try:
        return 0 if convert(args.tlog, args.output_dir or args.tlog.parent) else 1
    except (OSError, ValueError) as exc:
        parser.exit(1, f"{exc}\n")


if __name__ == "__main__":
    sys.exit(main())
