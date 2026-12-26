#!/usr/bin/env python3
"""Decode a BAM4 flight log (BAMnnnnn.BIN) into CSV.

The file is a circular buffer of 232-byte records (sd_log_record_t in
Core/Inc/sd_logger.h). Unwritten space is erased (0x00/0xFF), so we keep every
record with a valid magic and sort by seq. Gaps in seq are dropped samples.

    python bamlog_to_csv.py BAM00001.BIN [out.csv]
    python bamlog_to_csv.py --selftest
"""
import csv
import struct
import sys

MAGIC = 0x344D4142  # "BAM4"

# Mirrors sd_log_record_t: header, reco_message_t (Core/Inc/comms.h), then
# sd_log_imu2_t (log-only LSM6DSV32X, body frame). Keep in sync.
RECORD = struct.Struct("<IIII" "43f" "3B10B4B3x" "6f")
assert RECORD.size == 232
NFLAGS = 5
BARO_DEBUG = 1 << 5
BARO_REJECTED = 1 << 6

def _vec(name, n):
    return [f"{name}{i}" for i in range(n)]

COLUMNS = (
    ["seq", "time_ms", "launched", "baroV", "magV", "gpsV", "imu2V"]
    + _vec("q", 4) + ["long", "lat", "alt"] + ["vn", "ve", "vd"]
    + _vec("gb", 3) + _vec("ab", 3) + _vec("gsf", 3) + _vec("asf", 3)
    + _vec("accel", 3) + _vec("gyro", 3)
    + ["gps_lon", "gps_lat", "gps_alt"]  # magData field carries GPS LLA
    + ["temp", "pressure"] + _vec("unused_gpsData", 3)  # no longer written
    + ["isns_baroa_filt", "isns_maga_filt", "v_rail_5v", "v_rail_12v", "status",
       "fade_baro", "fade_gps"]
    + ["stage1", "stage2", "received"] + _vec("fault", 10)
    + ["blewUp", "drougeTimerEnable", "mainTimerEnable", "rbf_enabled"]
    + _vec("imu2_accel", 3) + _vec("imu2_gyro", 3)
)


# Flight Replay reuses seven floats starting at gpsData in the SD copy.
DEBUG_START = COLUMNS.index("unused_gpsData0")
DEBUG_FIELDS = ["baro_K_att_x", "baro_K_att_y", "baro_K_att_z",
                "baro_innovation_Pa", "baro_S_Pa2", "baro_K_vn", "baro_K_ve"]
DEBUG_COLUMNS = (COLUMNS[:DEBUG_START] + DEBUG_FIELDS + COLUMNS[DEBUG_START + 7:]
                 + ["baro_NIS", "baro_delta_vn", "baro_delta_ve", "baro_rejected"])


def decode_csv(data):
    """Return CSV columns, rows sorted by seq, and the dropped sample count."""
    rows = []
    debug = None
    for off in range(0, len(data) - RECORD.size + 1, RECORD.size):
        magic, seq, time_ms, flags, *rest = RECORD.unpack_from(data, off)
        if magic != MAGIC:
            continue
        marked = bool(flags & BARO_DEBUG)
        if debug is not None and marked != debug:
            raise ValueError("Mixed replay diagnostic and standard records")
        debug = marked
        row = [seq, time_ms] + [(flags >> b) & 1 for b in range(NFLAGS)] + rest
        if debug:
            innovation, variance, kn, ke = row[DEBUG_START + 3:DEBUG_START + 7]
            nis = innovation ** 2 / variance if variance > 0 else float("nan")
            rejected = bool(flags & BARO_REJECTED)
            row.extend([nis, 0 if rejected else kn * innovation,
                        0 if rejected else ke * innovation, int(rejected)])
        rows.append(row)
    rows.sort(key=lambda r: r[0])
    dropped = sum(b[0] - a[0] - 1 for a, b in zip(rows, rows[1:]))
    return DEBUG_COLUMNS if debug else COLUMNS, rows, dropped


def decode(data):
    _, rows, dropped = decode_csv(data)
    return rows, dropped


def selftest():
    def rec(seq):
        return RECORD.pack(MAGIC, seq, seq * 5, 0b11011, *([1.5] * 43),
                           *([0] * 17), *range(6))
    # Wrapped buffer: newest (3, 4) overwrote the oldest; seq 1 was dropped;
    # tail is erased space.
    data = rec(3) + rec(4) + rec(0) + rec(2) + b"\xff" * RECORD.size + b"\x00" * 300
    rows, dropped = decode(data)
    assert [r[0] for r in rows] == [0, 2, 3, 4], rows
    assert dropped == 1
    assert rows[0][2:7] == [1, 1, 0, 1, 1]
    # gpsData follows temperature and pressure in the current reco_message_t.
    assert rows[0][40:43] == [1.5, 1.5, 1.5]
    assert rows[0][-6:] == [0, 1, 2, 3, 4, 5]
    assert len(rows[0]) == len(COLUMNS)
    fields = [0.0] * 43
    fields[33:40] = [1, 2, 3, -6, 4, 0.5, -2]
    sample = RECORD.pack(MAGIC, 0, 0, BARO_DEBUG | 2, *fields, *([0] * 17), *range(6))
    columns, rows, _ = decode_csv(sample)
    assert columns[40:47] == DEBUG_FIELDS and len(columns) == len(rows[0])
    assert rows[0][40:47] == fields[33:40]
    assert rows[0][-4:] == [9, -3, 12, 0]
    fields[36] = 8
    rejected = RECORD.pack(MAGIC, 1, 5, BARO_DEBUG | BARO_REJECTED | 2,
                           *fields, *([0] * 17), *range(6))
    assert decode(sample + rejected)[0][1][-4:] == [16, 0, 0, 1]
    print("selftest ok")


def main():
    if sys.argv[1:] == ["--selftest"]:
        return selftest()
    if not 2 <= len(sys.argv) <= 3:
        sys.exit(__doc__)
    src = sys.argv[1]
    dst = sys.argv[2] if len(sys.argv) == 3 else src.rsplit(".", 1)[0] + ".csv"
    with open(src, "rb") as f:
        columns, rows, dropped = decode_csv(f.read())
    with open(dst, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(columns)
        w.writerows(rows)
    print(f"{len(rows)} records -> {dst} ({dropped} dropped)")


if __name__ == "__main__":
    main()
