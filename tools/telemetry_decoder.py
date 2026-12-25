#!/usr/bin/env python3
"""
Heuristic-01 Binary CRC-16 Telemetry Decoder.

Decodes 68-byte little-endian TelemetryFrame_t packets (Core/Inc/telemetry_proto.h)
from TCP (ESP-link / WiFi UART bridge), Serial UART/USB-CDC, or an offline binary file.
Handles mixed ASCII debug logs and binary frames seamlessly via sync + CRC-16 resync.

Examples:
  python3 tools/telemetry_decoder.py --self-test
  python3 tools/telemetry_decoder.py --tcp 192.168.1.21:23 --auto-start --show-logs
  python3 tools/telemetry_decoder.py --serial /dev/ttyUSB0 --baud 460800 --auto-start --csv run.csv
  python3 tools/telemetry_decoder.py --file capture.bin --csv decoded.csv
"""

from __future__ import annotations

import argparse
import csv
import math
import socket
import struct
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import BinaryIO, Callable, List, Optional, Tuple

SYNC0 = 0xAA
SYNC1 = 0x55
SYNC_BYTES = bytes((SYNC0, SYNC1))
PROTO_VERSION = 0x01
PAYLOAD_LEN = 62
FRAME_SIZE = 68

# Matches Core/Inc/telemetry_proto.h (66 bytes after 2-byte sync0/sync1)
BODY_STRUCT = struct.Struct("<BB H I hhh fff ff fff fff hh BB H")
assert BODY_STRUCT.size == FRAME_SIZE - 2, f"Expected {FRAME_SIZE - 2}, got {BODY_STRUCT.size}"

FLAG_BITS: Tuple[Tuple[int, str], ...] = (
    (1 << 0, "ARM"),
    (1 << 1, "FLIP"),
    (1 << 2, "IMU"),
    (1 << 3, "HT"),
    (1 << 4, "JOY"),
    (1 << 5, "TEST"),
    (1 << 6, "TOF"),
    (1 << 7, "NAV"),
)


def crc16_ccitt_false(data: bytes | bytearray | memoryview) -> int:
    """CRC-16/CCITT-FALSE: poly=0x1021, init=0xFFFF, refin=False, refout=False, xorout=0x0000."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def format_flags(flags: int) -> str:
    active = [name for mask, name in FLAG_BITS if flags & mask]
    return ",".join(active) if active else "-"


@dataclass
class TelemetryFrame:
    version: int
    payload_len: int
    seq: int
    ts_ms: int
    tof_l_mm: int
    tof_f_mm: int
    tof_r_mm: int
    pose_x: float
    pose_y: float
    pose_theta: float
    pose_v: float
    pose_omega: float
    imu_heading_rad: float
    target_heading_rad: float
    gyro_z_rads: float
    y_err: float
    v_cmd: float
    omega_cmd: float
    enc_a: int
    enc_b: int
    flags: int
    reserved: int
    crc16: int

    @property
    def pose_theta_deg(self) -> float:
        return math.degrees(self.pose_theta)

    @property
    def imu_heading_deg(self) -> float:
        return math.degrees(self.imu_heading_rad)

    @property
    def target_heading_deg(self) -> float:
        return math.degrees(self.target_heading_rad)

    @property
    def gyro_z_dps(self) -> float:
        return math.degrees(self.gyro_z_rads)

    def to_bytes(self) -> bytes:
        body_no_crc = BODY_STRUCT.pack(
            self.version,
            self.payload_len,
            self.seq & 0xFFFF,
            self.ts_ms & 0xFFFFFFFF,
            self.tof_l_mm,
            self.tof_f_mm,
            self.tof_r_mm,
            self.pose_x,
            self.pose_y,
            self.pose_theta,
            self.pose_v,
            self.pose_omega,
            self.imu_heading_rad,
            self.target_heading_rad,
            self.gyro_z_rads,
            self.y_err,
            self.v_cmd,
            self.omega_cmd,
            self.enc_a,
            self.enc_b,
            self.flags & 0xFF,
            self.reserved & 0xFF,
            0,
        )[:-2]
        crc = crc16_ccitt_false(body_no_crc)
        return SYNC_BYTES + body_no_crc + struct.pack("<H", crc)


CSV_HEADERS = [
    "host_time_s",
    "seq",
    "ts_ms",
    "tof_l_mm",
    "tof_f_mm",
    "tof_r_mm",
    "pose_x_m",
    "pose_y_m",
    "pose_theta_rad",
    "pose_theta_deg",
    "pose_v_mps",
    "pose_omega_rads",
    "imu_heading_rad",
    "imu_heading_deg",
    "target_heading_rad",
    "target_heading_deg",
    "gyro_z_rads",
    "gyro_z_dps",
    "y_err_mm",
    "v_cmd_mps",
    "omega_cmd_rads",
    "enc_a",
    "enc_b",
    "flags_hex",
    "flags_str",
    "crc16_hex",
]


def frame_to_csv_row(host_time_s: float, f: TelemetryFrame) -> List[object]:
    return [
        f"{host_time_s:.6f}",
        f.seq,
        f.ts_ms,
        f.tof_l_mm,
        f.tof_f_mm,
        f.tof_r_mm,
        f"{f.pose_x:.5f}",
        f"{f.pose_y:.5f}",
        f"{f.pose_theta:.5f}",
        f"{f.pose_theta_deg:.2f}",
        f"{f.pose_v:.4f}",
        f"{f.pose_omega:.4f}",
        f"{f.imu_heading_rad:.5f}",
        f"{f.imu_heading_deg:.2f}",
        f"{f.target_heading_rad:.5f}",
        f"{f.target_heading_deg:.2f}",
        f"{f.gyro_z_rads:.5f}",
        f"{f.gyro_z_dps:.2f}",
        f"{f.y_err:.2f}",
        f"{f.v_cmd:.4f}",
        f"{f.omega_cmd:.4f}",
        f.enc_a,
        f.enc_b,
        f"0x{f.flags:02X}",
        format_flags(f.flags),
        f"0x{f.crc16:04X}",
    ]


class TelemetryStreamParser:
    """Streaming resync parser supporting interleaved ASCII log lines and binary CRC-16 frames."""

    def __init__(self, on_log_line: Optional[Callable[[str], None]] = None) -> None:
        self._buf = bytearray()
        self._ascii_buf = bytearray()
        self._on_log_line = on_log_line
        self.ok_frames = 0
        self.crc_errors = 0
        self.dropped_frames = 0
        self.resync_bytes = 0
        self._last_seq: Optional[int] = None

    def _emit_non_frame_bytes(self, chunk: bytes | bytearray) -> None:
        self.resync_bytes += len(chunk)
        if self._on_log_line is None:
            return
        for b in chunk:
            if b == 0x0A:  # '\n'
                line = self._ascii_buf.decode("ascii", errors="ignore").rstrip("\r")
                self._ascii_buf.clear()
                if line:
                    self._on_log_line(line)
            elif b == 0x0D or b == 0x09 or 0x20 <= b <= 0x7E:
                if len(self._ascii_buf) < 512:
                    self._ascii_buf.append(b)
            else:
                # Non-printable garbage byte: flush any buffered readable text first if newline missed
                if self._ascii_buf:
                    self._ascii_buf.clear()

    def flush_logs(self) -> None:
        if self._on_log_line is not None and self._ascii_buf:
            line = self._ascii_buf.decode("ascii", errors="ignore").rstrip("\r")
            self._ascii_buf.clear()
            if line:
                self._on_log_line(line)

    def feed(self, data: bytes) -> List[TelemetryFrame]:
        frames: List[TelemetryFrame] = []
        if not data:
            return frames
        self._buf.extend(data)

        while True:
            idx = self._buf.find(SYNC_BYTES)
            if idx == -1:
                # Keep trailing 0xAA in case next chunk starts with 0x55
                if len(self._buf) > 0 and self._buf[-1] == SYNC0:
                    if len(self._buf) > 1:
                        self._emit_non_frame_bytes(self._buf[:-1])
                        del self._buf[:-1]
                else:
                    if self._buf:
                        self._emit_non_frame_bytes(self._buf)
                        self._buf.clear()
                break

            if idx > 0:
                self._emit_non_frame_bytes(self._buf[:idx])
                del self._buf[:idx]

            # Need at least 4 bytes to validate header (sync0, sync1, version, payload_len)
            if len(self._buf) < 4:
                break

            if self._buf[2] != PROTO_VERSION or self._buf[3] != PAYLOAD_LEN:
                # False sync; advance by 1 byte so overlapping 0xAA 0x55 is never missed
                self._emit_non_frame_bytes(self._buf[:1])
                del self._buf[:1]
                continue

            if len(self._buf) < FRAME_SIZE:
                break

            crc_calc = crc16_ccitt_false(memoryview(self._buf)[2 : FRAME_SIZE - 2])
            fields = BODY_STRUCT.unpack_from(self._buf, 2)
            crc_recv = fields[-1]

            if crc_calc != crc_recv:
                self.crc_errors += 1
                # Advance by 1 byte so a valid sync inside the corrupted region is still found
                self._emit_non_frame_bytes(self._buf[:1])
                del self._buf[:1]
                continue

            frame = TelemetryFrame(*fields)
            del self._buf[:FRAME_SIZE]

            if self._last_seq is not None:
                expected = (self._last_seq + 1) & 0xFFFF
                if frame.seq != expected:
                    gap = (frame.seq - expected) & 0xFFFF
                    if 0 < gap < 0x8000:
                        self.dropped_frames += gap
            self._last_seq = frame.seq
            self.ok_frames += 1
            frames.append(frame)

        return frames


def parse_host_port(spec: str) -> Tuple[str, int]:
    if ":" not in spec:
        raise argparse.ArgumentTypeError("TCP endpoint must be HOST:PORT (e.g. 192.168.1.21:23)")
    host, port_str = spec.rsplit(":", 1)
    try:
        port = int(port_str)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"Invalid TCP port: {port_str}") from exc
    if not (1 <= port <= 65535):
        raise argparse.ArgumentTypeError(f"TCP port out of range: {port}")
    return host, port


def run_self_test() -> int:
    # 1. Standard CRC-16/CCITT-FALSE check vector ("123456789" -> 0x29B1)
    check = crc16_ccitt_false(b"123456789")
    assert check == 0x29B1, f"CRC check value mismatch: 0x{check:04X} != 0x29B1"

    def make_sample(seq: int, ts_ms: int, heading_deg: float) -> TelemetryFrame:
        return TelemetryFrame(
            version=PROTO_VERSION,
            payload_len=PAYLOAD_LEN,
            seq=seq,
            ts_ms=ts_ms,
            tof_l_mm=105,
            tof_f_mm=340,
            tof_r_mm=98,
            pose_x=0.42,
            pose_y=-0.03,
            pose_theta=0.05,
            pose_v=0.20,
            pose_omega=-0.12,
            imu_heading_rad=math.radians(heading_deg),
            target_heading_rad=0.0,
            gyro_z_rads=-0.11,
            y_err=-7.0,
            v_cmd=0.30,
            omega_cmd=-0.08,
            enc_a=14,
            enc_b=15,
            flags=0xC5,  # ARM | IMU | TOF | NAV
            reserved=0,
            crc16=0,
        )

    f0 = make_sample(seq=10, ts_ms=1000, heading_deg=1.5)
    b0 = f0.to_bytes()
    assert len(b0) == FRAME_SIZE, f"Encoded size {len(b0)} != {FRAME_SIZE}"

    # 2. Corrupted 1-bit frame
    f_bad = make_sample(seq=11, ts_ms=1020, heading_deg=2.0)
    b_bad = bytearray(f_bad.to_bytes())
    b_bad[14] ^= 0x01  # Flip 1 bit in tof_r_mm

    # 3. Dropped seq=12 -> next valid frame is seq=13 (gap of 2: seq 11 corrupted + seq 12 missing)
    f3 = make_sample(seq=13, ts_ms=1060, heading_deg=-0.75)
    b3 = f3.to_bytes()

    # 4. Mixed stream with ASCII logs + false sync bytes + fragmented chunks
    stream = (
        b"[1000 us] >>> Binary Telemetry ENABLED (50 Hz) <<<\r\n"
        + b"\xAA\x55\x99\x00"  # false sync
        + b0
        + b"[1015 us] Motor State: 1 (armed)\r\n"
        + bytes(b_bad)
        + b"[1050 us] Info: ok\r\n"
        + b3
    )

    logs: List[str] = []
    parser = TelemetryStreamParser(on_log_line=logs.append)
    decoded: List[TelemetryFrame] = []
    # Feed in awkward 7-byte chunks to exercise partial-frame buffering
    for offset in range(0, len(stream), 7):
        decoded.extend(parser.feed(stream[offset : offset + 7]))
    parser.flush_logs()

    assert len(decoded) == 2, f"Expected 2 valid frames, got {len(decoded)}"
    assert parser.ok_frames == 2, f"ok_frames={parser.ok_frames}"
    assert parser.crc_errors == 1, f"crc_errors={parser.crc_errors}"
    assert parser.dropped_frames == 2, f"dropped_frames={parser.dropped_frames} (expected 2: seq 11 & 12)"

    assert decoded[0].seq == 10 and decoded[0].tof_l_mm == 105 and decoded[0].tof_f_mm == 340
    assert math.isclose(decoded[0].imu_heading_deg, 1.5, abs_tol=1e-4)
    assert decoded[0].enc_a == 14 and decoded[0].enc_b == 15
    assert decoded[1].seq == 13 and math.isclose(decoded[1].imu_heading_deg, -0.75, abs_tol=1e-4)
    assert any("Binary Telemetry ENABLED" in line for line in logs), f"Missing ASCII log: {logs}"
    assert any("Motor State: 1 (armed)" in line for line in logs), f"Missing ASCII log: {logs}"
    assert any("Info: ok" in line for line in logs), f"Missing ASCII log: {logs}"

    print(
        f"SELF-TEST PASSED: CRC(123456789)=0x{check:04X}, frame={FRAME_SIZE}B, "
        f"ok={parser.ok_frames}, crc_err={parser.crc_errors}, drop={parser.dropped_frames}, "
        f"logs={len(logs)}"
    )
    return 0


def format_live_line(hz: float, f: TelemetryFrame, parser: TelemetryStreamParser) -> str:
    return (
        f"{hz:5.1f}Hz #{f.seq:5d} t={f.ts_ms:7d}ms | "
        f"ToF L:{f.tof_l_mm:3d} F:{f.tof_f_mm:3d} R:{f.tof_r_mm:3d} | "
        f"Pose({f.pose_x:+.2f},{f.pose_y:+.2f},{f.pose_theta_deg:+6.1f}d) v={f.pose_v:+.2f} | "
        f"IMU={f.imu_heading_deg:+6.1f}d Tgt={f.target_heading_deg:+6.1f}d gz={f.gyro_z_dps:+6.1f} | "
        f"enc=({f.enc_a:+3d},{f.enc_b:+3d}) [{format_flags(f.flags)}] "
        f"ok={parser.ok_frames} err={parser.crc_errors} drop={parser.dropped_frames}"
    )


def main() -> int:
    ap = argparse.ArgumentParser(description="Heuristic-01 Binary CRC-16 Telemetry Decoder")
    src = ap.add_mutually_exclusive_group()
    src.add_argument("--tcp", type=parse_host_port, default=None, help="TCP HOST:PORT (default 192.168.1.21:23)")
    src.add_argument("--serial", type=str, default=None, help="Serial device path (e.g. /dev/ttyUSB0 or COM5)")
    src.add_argument("--file", type=Path, default=None, help="Offline binary capture file to decode")
    ap.add_argument("--baud", type=int, default=460800, help="Serial baud rate (default 460800)")
    ap.add_argument("--auto-start", action="store_true", help="Send TEL,1 on connect and TEL,0 on exit")
    ap.add_argument("--csv", type=Path, default=None, help="Write decoded packets to CSV file")
    ap.add_argument("--raw-save", type=Path, default=None, help="Save raw received bytes to file")
    ap.add_argument("--show-logs", action="store_true", help="Print interleaved ASCII log lines")
    ap.add_argument("--quiet", action="store_true", help="Suppress live telemetry console printout")
    ap.add_argument("--print-hz", type=float, default=10.0, help="Live console print rate in Hz (default 10)")
    ap.add_argument("--self-test", action="store_true", help="Run built-in protocol/CRC/resync self-test")
    args = ap.parse_args()

    if args.self_test:
        return run_self_test()

    if args.tcp is None and args.serial is None and args.file is None:
        args.tcp = ("192.168.1.21", 23)

    csv_file = None
    csv_writer = None
    raw_file: Optional[BinaryIO] = None

    if args.csv is not None:
        csv_file = args.csv.open("w", newline="", encoding="utf-8")
        csv_writer = csv.writer(csv_file)
        csv_writer.writerow(CSV_HEADERS)

    if args.raw_save is not None:
        raw_file = args.raw_save.open("wb")

    def on_log(line: str) -> None:
        if args.show_logs:
            print(f"[LOG] {line}")

    parser = TelemetryStreamParser(on_log_line=on_log if args.show_logs else None)
    start_time = time.monotonic()
    win_start = start_time
    win_frames = 0
    live_hz = 0.0
    last_print = 0.0
    print_period = (1.0 / args.print_hz) if args.print_hz > 0 else 0.0

    def handle_chunk(chunk: bytes) -> None:
        nonlocal win_start, win_frames, live_hz, last_print
        if raw_file is not None and chunk:
            raw_file.write(chunk)
        frames = parser.feed(chunk)
        now = time.monotonic()
        for f in frames:
            if csv_writer is not None:
                csv_writer.writerow(frame_to_csv_row(now - start_time, f))
            win_frames += 1
            dt_win = now - win_start
            if dt_win >= 0.5:
                live_hz = win_frames / dt_win
                win_start = now
                win_frames = 0
            if not args.quiet and (print_period == 0.0 or (now - last_print) >= print_period):
                last_print = now
                print(format_live_line(live_hz, f, parser))

    try:
        if args.file is not None:
            with args.file.open("rb") as fh:
                while True:
                    chunk = fh.read(4096)
                    if not chunk:
                        break
                    handle_chunk(chunk)
            parser.flush_logs()
        elif args.serial is not None:
            try:
                import serial  # type: ignore
            except ImportError:
                print("ERROR: pyserial is required for --serial (install with: pip install pyserial)", file=sys.stderr)
                return 2
            with serial.Serial(args.serial, args.baud, timeout=0.1) as ser:
                print(f"Connected to serial {args.serial} @ {args.baud} baud")
                if args.auto_start:
                    ser.write(b"TEL,1\n")
                try:
                    while True:
                        chunk = ser.read(512)
                        if chunk:
                            handle_chunk(chunk)
                except KeyboardInterrupt:
                    pass
                finally:
                    if args.auto_start:
                        try:
                            ser.write(b"TEL,0\n")
                            ser.flush()
                        except Exception:
                            pass
        else:
            host, port = args.tcp
            print(f"Connecting to TCP {host}:{port} ...")
            with socket.create_connection((host, port), timeout=5.0) as sock:
                sock.settimeout(0.2)
                print(f"Connected to TCP {host}:{port}")
                if args.auto_start:
                    sock.sendall(b"TEL,1\n")
                try:
                    while True:
                        try:
                            chunk = sock.recv(1024)
                            if not chunk:
                                print("TCP connection closed by peer.")
                                break
                            handle_chunk(chunk)
                        except socket.timeout:
                            continue
                except KeyboardInterrupt:
                    pass
                finally:
                    if args.auto_start:
                        try:
                            sock.sendall(b"TEL,0\n")
                        except Exception:
                            pass
    finally:
        if csv_file is not None:
            csv_file.close()
        if raw_file is not None:
            raw_file.close()

    print(
        f"Summary: ok_frames={parser.ok_frames} crc_errors={parser.crc_errors} "
        f"dropped_frames={parser.dropped_frames} resync_bytes={parser.resync_bytes}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
