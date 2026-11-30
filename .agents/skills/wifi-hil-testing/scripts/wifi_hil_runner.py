#!/usr/bin/env python3
"""
Wi-Fi Hardware-in-the-Loop (HIL) Test, Telemetry & Debug Runner
Target: ECE 306 MSP430FR2355 + ESP32-WROOM Robot Car (Project 10 Protocol)

Uses Python stdlib only for Wi-Fi TCP + ntfy.sh telemetry/suites.
Lazy-imports pyserial only when invoking the `serial-diag` subcommand.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import re
import socket
import sys
import threading
import time
import urllib.error
import urllib.request
from typing import Any, Callable, Dict, List, Optional, Tuple

DEFAULT_TCP_PORT = 8181
DEFAULT_PIN = "1234"
DEFAULT_SERIAL_BAUD = 115200
NTFY_TOPIC = "ece306-car-8f3c91a4"
TOF_MAX_CLEAR_MM = 9999
TOF_STOP_DEFAULT_MM = 130
MIN_SENSOR_RAIL_CV = 500  # 5.00V required for I2C sensors

TEL_REGEX = re.compile(
    r"#TEL\s+A=(-?\d+)\s+D=(-?\d+)\s+V=(-?\d+)\s+X=(-?\d+)\s+Y=(-?\d+)\s+F=(-?\d+)"
    r"(?:\s+B=(\d+)\s+L=(\d+)\s+T=(\d+)\s+P=(\d+)(?:\s+S=(\d+))?)?"
)
NTFY_PAYLOAD_REGEX = re.compile(
    r"^(.*?)\s+((?:\d{1,3}\.){3}\d{1,3}):(\d+)\s+V:([0-9.]+V)\s*$"
)
IP_ONLY_REGEX = re.compile(r"((?:\d{1,3}\.){3}\d{1,3})")

FLAG_MOVING = 0x01
FLAG_STUCK = 0x02
FLAG_TURNING = 0x04
FLAG_IMU_VALID = 0x08
FLAG_TOF_GUARD = 0x10
FLAG_IR_CAL = 0x20

BL_STAGE_NAMES: Dict[int, str] = {
    0: "NONE",
    1: "START",
    2: "INTERCEPT",
    3: "TURN",
    4: "TRAVEL",
    5: "CIRCLE",
    6: "EXIT",
    7: "STOP",
}


@dataclass
class NtfyAnnouncement:
    msg_id: str
    timestamp_sec: int
    ssid: str
    ip: str
    port: int
    battery: str
    raw_message: str


@dataclass
class TelemetryFrame:
    seq: int
    ts_rel: float
    angle_deg: int
    tof_mm: int
    vbat_cv: int
    x_cm: int
    y_cm: int
    flags: int
    bl_stage: int
    bl_laps: int
    course_secs: int
    arrived_pad: int
    raw: str
    tof_stop_mm: Optional[int] = None

    @property
    def is_moving(self) -> bool:
        return (self.flags & FLAG_MOVING) != 0

    @property
    def is_stuck(self) -> bool:
        return (self.flags & FLAG_STUCK) != 0

    @property
    def is_turning(self) -> bool:
        return (self.flags & FLAG_TURNING) != 0

    @property
    def imu_valid(self) -> bool:
        return (self.flags & FLAG_IMU_VALID) != 0 and self.angle_deg >= 0

    @property
    def tof_guard(self) -> bool:
        return (self.flags & FLAG_TOF_GUARD) != 0

    @property
    def ir_cal(self) -> bool:
        return (self.flags & FLAG_IR_CAL) != 0

    @property
    def is_bl_active(self) -> bool:
        return 1 <= self.bl_stage <= 6

    @property
    def vbat_v(self) -> float:
        return self.vbat_cv / 100.0

    @property
    def bl_stage_name(self) -> str:
        return BL_STAGE_NAMES.get(self.bl_stage, f"UNK({self.bl_stage})")

    def flag_names(self) -> List[str]:
        names: List[str] = []
        if self.is_moving:
            names.append("MOVING")
        if self.is_stuck:
            names.append("STUCK")
        if self.is_turning:
            names.append("TURNING")
        if self.imu_valid:
            names.append("IMU")
        if self.tof_guard:
            names.append("TOF_G")
        if self.ir_cal:
            names.append("IR_CAL")
        return names

    def format_compact(self) -> str:
        ang_s = f"{self.angle_deg:3d}d" if self.angle_deg >= 0 else " N/A"
        if self.tof_mm < 0:
            tof_s = "  N/A"
        elif self.tof_mm >= TOF_MAX_CLEAR_MM:
            tof_s = "  OOR"
        else:
            tof_s = f"{self.tof_mm:4d}mm"
        flags_s = "|".join(self.flag_names()) or "NONE"
        s_str = f" S={self.tof_stop_mm}" if self.tof_stop_mm is not None else ""
        return (
            f"[TEL +{self.ts_rel:6.2f}s #{self.seq:03d}] "
            f"A={ang_s} D={tof_s} V={self.vbat_v:4.2f}V "
            f"XY=({self.x_cm:4d},{self.y_cm:4d}) "
            f"B={self.bl_stage}({self.bl_stage_name}) L={self.bl_laps} "
            f"T={self.course_secs:3d}s P={self.arrived_pad}{s_str} [{flags_s}]"
        )

    def to_dict(self) -> Dict[str, Any]:
        return {
            "seq": self.seq,
            "ts_rel": round(self.ts_rel, 3),
            "angle_deg": self.angle_deg,
            "tof_mm": self.tof_mm,
            "vbat_cv": self.vbat_cv,
            "x_cm": self.x_cm,
            "y_cm": self.y_cm,
            "flags": self.flags,
            "bl_stage": self.bl_stage,
            "bl_stage_name": self.bl_stage_name,
            "bl_laps": self.bl_laps,
            "course_secs": self.course_secs,
            "arrived_pad": self.arrived_pad,
            "tof_stop_mm": self.tof_stop_mm,
            "flag_names": self.flag_names(),
        }


def normalize_command(cmd: str, pin: str = DEFAULT_PIN) -> str:
    clean = cmd.strip()
    if not clean:
        raise ValueError("Empty command")
    if clean.startswith("^"):
        return clean
    return f"^{pin}{clean}"


def heading_delta_deg(start_deg: int, end_deg: int) -> int:
    """Signed shortest angular change from start_deg to end_deg in [-180, +180]."""
    delta = (end_deg - start_deg) % 360
    if delta > 180:
        delta -= 360
    return delta


def parse_telemetry_line(
    line: str, seq: int = 0, ts_rel: float = 0.0
) -> Optional[TelemetryFrame]:
    m = TEL_REGEX.search(line.strip())
    if not m:
        return None
    return TelemetryFrame(
        seq=seq,
        ts_rel=ts_rel,
        angle_deg=int(m.group(1)),
        tof_mm=int(m.group(2)),
        vbat_cv=int(m.group(3)),
        x_cm=int(m.group(4)),
        y_cm=int(m.group(5)),
        flags=int(m.group(6)),
        bl_stage=int(m.group(7)) if m.group(7) is not None else 0,
        bl_laps=int(m.group(8)) if m.group(8) is not None else 0,
        course_secs=int(m.group(9)) if m.group(9) is not None else 0,
        arrived_pad=int(m.group(10)) if m.group(10) is not None else 0,
        raw=line.strip(),
        tof_stop_mm=int(m.group(11)) if m.group(11) is not None else None,
    )


def parse_ntfy_line(json_line: str) -> Optional[NtfyAnnouncement]:
    trimmed = json_line.strip()
    if trimmed.startswith("data:"):
        trimmed = trimmed[len("data:") :].strip()
    if not trimmed.startswith("{"):
        return None
    try:
        obj = json.loads(trimmed)
    except json.JSONDecodeError:
        return None
    if obj.get("event") != "message":
        return None
    msg = str(obj.get("message", "")).strip()
    if not msg:
        return None

    msg_id = str(obj.get("id", ""))
    ts = int(obj.get("time", 0) or 0)
    m = NTFY_PAYLOAD_REGEX.match(msg)
    if m:
        ssid = m.group(1).strip() or "Unknown"
        ip = m.group(2)
        port = int(m.group(3))
        volt = m.group(4)
        return NtfyAnnouncement(msg_id, ts, ssid, ip, port, volt, msg)

    ip_m = IP_ONLY_REGEX.search(msg)
    if not ip_m:
        return None
    return NtfyAnnouncement(msg_id, ts, "Wi-Fi", ip_m.group(1), DEFAULT_TCP_PORT, "--", msg)


def discover_via_ntfy(since: str = "12h", timeout: float = 5.0) -> List[NtfyAnnouncement]:
    url = f"https://ntfy.sh/{NTFY_TOPIC}/json?poll=1&since={since}"
    req = urllib.request.Request(url, method="GET")
    items: List[NtfyAnnouncement] = []
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        for raw_line in resp:
            line = raw_line.decode("utf-8", errors="replace")
            parsed = parse_ntfy_line(line)
            if parsed is not None:
                items.append(parsed)
    return items


class CarWifiClient:
    """Thread-safe Wi-Fi TCP client for ECE 306 Project 10 command & #TEL telemetry."""

    def __init__(
        self,
        host: str,
        port: int = DEFAULT_TCP_PORT,
        pin: str = DEFAULT_PIN,
        quiet: bool = False,
        json_log_path: Optional[str] = None,
    ) -> None:
        self.host = host.strip()
        self.port = port
        self.pin = pin
        self.quiet = quiet
        self.json_log_path = json_log_path

        self._sock: Optional[socket.socket] = None
        self._send_lock = threading.Lock()
        self._cond = threading.Condition()
        self._stop_evt = threading.Event()
        self._reader_thread: Optional[threading.Thread] = None
        self._start_mono = time.monotonic()

        self.frames: List[TelemetryFrame] = []
        self.non_tel_lines: List[str] = []
        self.disconnect_reason: Optional[str] = None
        self._log_file = None

    def connect(self, timeout: float = 4.0) -> None:
        if self.json_log_path:
            self._log_file = open(self.json_log_path, "a", encoding="utf-8")

        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
        sock.settimeout(timeout)
        sock.connect((self.host, self.port))
        sock.settimeout(0.25)

        self._sock = sock
        self._start_mono = time.monotonic()
        self._stop_evt.clear()
        self._reader_thread = threading.Thread(
            target=self._reader_loop, name="car-wifi-rx", daemon=True
        )
        self._reader_thread.start()
        if not self.quiet:
            print(f"[CONN] Connected to {self.host}:{self.port}")

    def close(self) -> None:
        self._stop_evt.set()
        with self._send_lock:
            if self._sock is not None:
                try:
                    self._sock.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass
                try:
                    self._sock.close()
                except OSError:
                    pass
                self._sock = None
        if self._reader_thread is not None and self._reader_thread.is_alive():
            self._reader_thread.join(timeout=1.0)
        if self._log_file is not None:
            self._log_file.close()
            self._log_file = None

    def _rel_time(self) -> float:
        return time.monotonic() - self._start_mono

    def _reader_loop(self) -> None:
        buf = ""
        sock = self._sock
        if sock is None:
            return
        try:
            while not self._stop_evt.is_set():
                try:
                    chunk = sock.recv(1024)
                except socket.timeout:
                    continue
                if not chunk:
                    break
                buf += chunk.decode("ascii", errors="replace")
                while "\n" in buf or "\r" in buf:
                    if "\n" in buf:
                        line, buf = buf.split("\n", 1)
                    else:
                        line, buf = buf.split("\r", 1)
                    text = line.strip()
                    if text:
                        self._handle_line(text)
        except OSError as exc:
            if not self._stop_evt.is_set():
                self.disconnect_reason = str(exc)
        finally:
            with self._cond:
                self._cond.notify_all()

    def _handle_line(self, text: str) -> None:
        ts = self._rel_time()
        with self._cond:
            seq = len(self.frames) + 1
            frame = parse_telemetry_line(text, seq=seq, ts_rel=ts)
            if frame is not None:
                self.frames.append(frame)
                if self._log_file is not None:
                    self._log_file.write(json.dumps(frame.to_dict()) + "\n")
                    self._log_file.flush()
                if not self.quiet:
                    print(frame.format_compact())
                self._cond.notify_all()
            else:
                self.non_tel_lines.append(text)
                if self._log_file is not None:
                    self._log_file.write(
                        json.dumps({"ts_rel": round(ts, 3), "raw_line": text}) + "\n"
                    )
                    self._log_file.flush()
                if not self.quiet:
                    print(f"[RX  +{ts:6.2f}s] {text}")
                self._cond.notify_all()

    def current_seq(self) -> int:
        with self._cond:
            return len(self.frames)

    def latest_frame(self) -> Optional[TelemetryFrame]:
        with self._cond:
            return self.frames[-1] if self.frames else None

    def send(self, cmd: str) -> str:
        norm = normalize_command(cmd, self.pin)
        wire = (norm if norm.endswith("\r\n") else f"{norm}\r\n").encode("ascii")
        with self._send_lock:
            if self._sock is None:
                raise RuntimeError("Socket is not connected")
            self._sock.sendall(wire)
        if not self.quiet:
            print(f"[TX  +{self._rel_time():6.2f}s] {norm}")
        if self._log_file is not None:
            self._log_file.write(
                json.dumps({"ts_rel": round(self._rel_time(), 3), "tx": norm}) + "\n"
            )
            self._log_file.flush()
        return norm

    def emergency_stop(self) -> None:
        try:
            self.send(f"^{self.pin}S0000")
        except Exception:
            pass

    def wait_for_telemetry(
        self,
        timeout: float = 3.0,
        min_seq: Optional[int] = None,
        predicate: Optional[Callable[[TelemetryFrame], bool]] = None,
    ) -> Optional[TelemetryFrame]:
        deadline = time.monotonic() + timeout
        target_seq = 1 if min_seq is None else min_seq
        with self._cond:
            while True:
                for f in reversed(self.frames):
                    if f.seq < target_seq:
                        break
                    if predicate is None or predicate(f):
                        return f
                remaining = deadline - time.monotonic()
                if remaining <= 0 or self._stop_evt.is_set():
                    return None
                self._cond.wait(timeout=remaining)

    def handshake_probe(self, retries: int = 3, wait_each: float = 1.5) -> Optional[TelemetryFrame]:
        for _ in range(retries):
            next_seq = self.current_seq() + 1
            self.send(f"^{self.pin}?0000")
            frame = self.wait_for_telemetry(timeout=wait_each, min_seq=next_seq)
            if frame is not None:
                return frame
        return None

    def wait_until_idle(
        self,
        timeout: float = 10.0,
        start_grace_s: float = 0.6,
        settle_s: float = 0.35,
        min_seq: Optional[int] = None,
    ) -> Optional[TelemetryFrame]:
        start_t = time.monotonic()
        deadline = start_t + timeout
        saw_motion = False
        idle_since: Optional[float] = None
        last_seen_seq = (min_seq - 1) if min_seq is not None else 0

        while time.monotonic() < deadline:
            with self._cond:
                new_frames = [f for f in self.frames if f.seq > last_seen_seq]
                if new_frames:
                    last_seen_seq = new_frames[-1].seq
                    for f in new_frames:
                        if f.is_moving or f.is_turning:
                            saw_motion = True
                            idle_since = None
                        elif saw_motion or (time.monotonic() - start_t) >= start_grace_s:
                            if idle_since is None:
                                idle_since = time.monotonic()
                elif (
                    idle_since is not None
                    and (time.monotonic() - idle_since) >= settle_s
                ):
                    return self.frames[-1] if self.frames else None
                wait_slice = min(0.15, max(0.01, deadline - time.monotonic()))
                self._cond.wait(timeout=wait_slice)

            if idle_since is not None and (time.monotonic() - idle_since) >= settle_s:
                return self.latest_frame()
        return self.latest_frame()


def resolve_host(host: Optional[str]) -> str:
    if host:
        return host
    print(f"[INFO] No --host provided; polling ntfy.sh/{NTFY_TOPIC} ...")
    items = discover_via_ntfy(since="12h", timeout=6.0)
    if not items:
        raise RuntimeError(
            f"No announcements found on ntfy.sh/{NTFY_TOPIC}. Pass --host <IP> explicitly."
        )
    latest = items[-1]
    print(
        f"[INFO] Auto-discovered {latest.ip}:{latest.port} "
        f"(SSID='{latest.ssid}', V={latest.battery})"
    )
    return latest.ip


def print_probe_health(frame: TelemetryFrame) -> None:
    print("\n--- Pre-Flight Telemetry Summary ---")
    print(frame.format_compact())
    warnings: List[str] = []
    if frame.vbat_cv < MIN_SENSOR_RAIL_CV:
        warnings.append(
            f"Low battery rail ({frame.vbat_v:.2f}V < 5.00V): I2C sensors may be unpowered."
        )
    if not frame.imu_valid:
        warnings.append("IMU invalid (BNO055 missing or unpowered).")
    if frame.tof_mm < 0:
        warnings.append("VL53L0X ToF missing or unpowered.")
    elif frame.tof_mm <= TOF_STOP_DEFAULT_MM:
        warnings.append(
            f"Front obstacle within ToF stop range ({frame.tof_mm}mm <= ~{TOF_STOP_DEFAULT_MM}mm)."
        )
    if frame.is_stuck:
        warnings.append("STUCK flag latched (0x02) from previous TOF STOP or flow stall.")
    if not frame.ir_cal:
        warnings.append("IR sensor not calibrated (ir_cal=0); run Band 2 IR Cal before BL.")
    if frame.is_bl_active:
        warnings.append(f"Black-Line FSM currently active (B={frame.bl_stage} {frame.bl_stage_name}).")

    if warnings:
        print("Warnings:")
        for w in warnings:
            print(f"  - {w}")
    else:
        print("Health: ALL CHECKS NOMINAL")


def cmd_discover(args: argparse.Namespace) -> int:
    try:
        items = discover_via_ntfy(since=args.since, timeout=args.timeout)
    except Exception as exc:
        print(f"[ERR] ntfy.sh query failed: {exc}", file=sys.stderr)
        return 1

    if not items:
        print(f"No announcements found on ntfy.sh/{NTFY_TOPIC} (since={args.since}).")
        return 1

    print(f"Recent announcements on ntfy.sh/{NTFY_TOPIC}:")
    for idx, item in enumerate(items, 1):
        ts_str = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(item.timestamp_sec))
        print(
            f"  {idx:2d}. [{ts_str}] SSID='{item.ssid}' IP={item.ip}:{item.port} V={item.battery}"
        )
    latest = items[-1]
    print(f"\nLatest target: --host {latest.ip} --port {latest.port}")
    return 0


def cmd_probe(args: argparse.Namespace) -> int:
    host = resolve_host(args.host)
    client = CarWifiClient(
        host, args.port, args.pin, quiet=args.quiet, json_log_path=args.json_log
    )
    try:
        client.connect(timeout=args.connect_timeout)
        frame = client.handshake_probe(retries=3, wait_each=1.5)
        if frame is None:
            print(
                "[ERR] Connected, but received no #TEL reply to ^1234?0000.\n"
                "      Check: car in active Wi-Fi Ready state (not UART busy on ntfy POST) & pins clean.",
                file=sys.stderr,
            )
            return 2
        print_probe_health(frame)
        return 0
    finally:
        client.close()


def cmd_monitor(args: argparse.Namespace) -> int:
    host = resolve_host(args.host)
    client = CarWifiClient(
        host, args.port, args.pin, quiet=args.quiet, json_log_path=args.json_log
    )
    try:
        client.connect(timeout=args.connect_timeout)
        if client.handshake_probe(retries=2, wait_each=1.2) is None:
            print("[WARN] Initial probe timed out; continuing passive listen...")
        end_t = time.monotonic() + args.duration
        last_tx_t = time.monotonic()
        last_frame_count = len(client.frames)
        while time.monotonic() < end_t:
            time.sleep(0.2)
            cur_count = client.current_seq()
            if cur_count > last_frame_count:
                last_frame_count = cur_count
                last_tx_t = time.monotonic()
            elif args.poll_interval > 0 and (time.monotonic() - last_tx_t) >= args.poll_interval:
                client.send(f"^{args.pin}?0000")
                last_tx_t = time.monotonic()
        print(f"\n[DONE] Captured {client.current_seq()} #TEL frames in {args.duration:.1f}s.")
        return 0
    except KeyboardInterrupt:
        print("\n[INT] Monitor stopped.")
        return 0
    finally:
        client.close()


def cmd_send(args: argparse.Namespace) -> int:
    host = resolve_host(args.host)
    client = CarWifiClient(
        host, args.port, args.pin, quiet=args.quiet, json_log_path=args.json_log
    )
    try:
        client.connect(timeout=args.connect_timeout)
        client.handshake_probe(retries=2, wait_each=1.0)
        for raw_cmd in args.commands:
            next_seq = client.current_seq() + 1
            client.send(raw_cmd)
            if args.wait > 0:
                if args.wait_idle:
                    client.wait_until_idle(timeout=args.wait, min_seq=next_seq)
                else:
                    time.sleep(args.wait)
        return 0
    except KeyboardInterrupt:
        print("\n[INT] KeyboardInterrupt -> sending Emergency Stop!", file=sys.stderr)
        client.emergency_stop()
        return 130
    finally:
        if args.estop_on_exit:
            client.emergency_stop()
            time.sleep(0.2)
        client.close()


def _assert_check(
    results: List[Tuple[str, bool, str]],
    name: str,
    cond: bool,
    detail: str,
) -> None:
    results.append((name, cond, detail))
    tag = "PASS" if cond else "FAIL"
    print(f"  [{tag}] {name}: {detail}")


def _send_and_expect(
    client: CarWifiClient,
    cmd: str,
    timeout: float = 2.5,
    predicate: Optional[Callable[[TelemetryFrame], bool]] = None,
) -> Optional[TelemetryFrame]:
    next_seq = client.current_seq() + 1
    client.send(cmd)
    f = client.wait_for_telemetry(timeout=timeout, min_seq=next_seq, predicate=predicate)
    if f is None and predicate is not None:
        return client.latest_frame()
    return f


def _run_static_check(client: CarWifiClient) -> int:
    print("\n=== Suite: static-check (Zero Motion) ===")
    results: List[Tuple[str, bool, str]] = []

    f = client.handshake_probe(retries=3, wait_each=1.5)
    _assert_check(results, "Handshake ?0000", f is not None, f.format_compact() if f else "No #TEL")
    if f is None:
        return 1

    f = _send_and_expect(client, "Z0000", predicate=lambda x: x.x_cm == 0 and x.y_cm == 0 and not x.is_stuck)
    ok_z = f is not None and f.x_cm == 0 and f.y_cm == 0 and not f.is_stuck
    _assert_check(results, "Z0000 reset odom/stuck", ok_z, f.format_compact() if f else "No #TEL")

    f = _send_and_expect(client, "P0003", predicate=lambda x: x.arrived_pad == 3)
    _assert_check(results, "P0003 pad=3", f is not None and f.arrived_pad == 3, f"P={f.arrived_pad if f else '?'}")

    f = _send_and_expect(client, "P0000", predicate=lambda x: x.arrived_pad == 0)
    _assert_check(results, "P0000 clear pad", f is not None and f.arrived_pad == 0, f"P={f.arrived_pad if f else '?'}")

    f = _send_and_expect(client, "T0000", predicate=lambda x: not x.tof_guard)
    _assert_check(results, "T0000 ToF guard OFF", f is not None and not f.tof_guard, f"flags=0x{(f.flags if f else 0):02X}")

    f = _send_and_expect(client, "T0001", predicate=lambda x: x.tof_guard)
    _assert_check(results, "T0001 ToF guard ON", f is not None and f.tof_guard, f"flags=0x{(f.flags if f else 0):02X}")

    f = _send_and_expect(client, "X0000", predicate=lambda x: x.course_secs == 0 and x.arrived_pad == 0)
    _assert_check(
        results,
        "X0000 course reset",
        f is not None and f.course_secs == 0 and f.arrived_pad == 0,
        f"T={f.course_secs if f else '?'} P={f.arrived_pad if f else '?'}",
    )

    passed = sum(1 for _, ok, _ in results if ok)
    print(f"\nSummary: {passed}/{len(results)} passed")
    return 0 if passed == len(results) else 1


def _run_turn_check(client: CarWifiClient) -> int:
    print("\n=== Suite: turn-check (R0090 then L0090) ===")
    results: List[Tuple[str, bool, str]] = []
    f0 = _send_and_expect(client, "Z0000")
    if f0 is None or not f0.imu_valid:
        print("[ERR] Valid IMU telemetry required for turn-check.", file=sys.stderr)
        return 1
    a0 = f0.angle_deg

    s1 = client.current_seq() + 1
    client.send("R0090")
    f1 = client.wait_until_idle(timeout=8.0, min_seq=s1)
    if f1 is None:
        return 1
    dcw = heading_delta_deg(a0, f1.angle_deg)
    _assert_check(results, "R0090 CW turn", 70 <= dcw <= 110 and not f1.is_stuck, f"A0={a0} -> A1={f1.angle_deg} (delta={dcw:+d} deg, stuck={f1.is_stuck})")

    s2 = client.current_seq() + 1
    client.send("L0090")
    f2 = client.wait_until_idle(timeout=8.0, min_seq=s2)
    if f2 is None:
        return 1
    dccw = heading_delta_deg(f1.angle_deg, f2.angle_deg)
    net = heading_delta_deg(a0, f2.angle_deg)
    _assert_check(results, "L0090 CCW return", -110 <= dccw <= -70 and abs(net) <= 20, f"A1={f1.angle_deg} -> A2={f2.angle_deg} (delta={dccw:+d} deg, net={net:+d} deg)")
    return 0 if all(ok for _, ok, _ in results) else 1


def _run_drive_check(client: CarWifiClient) -> int:
    print("\n=== Suite: drive-check (D0020 20cm Flow Drive) ===")
    results: List[Tuple[str, bool, str]] = []
    f0 = _send_and_expect(client, "Z0000")
    if f0 is None:
        return 1
    if 0 < f0.tof_mm <= 400:
        print(f"[ABORT] Front obstacle too close ({f0.tof_mm}mm <= 400mm) for safe 20cm test.", file=sys.stderr)
        return 2

    s1 = client.current_seq() + 1
    client.send("D0020")
    f1 = client.wait_until_idle(timeout=8.0, min_seq=s1)
    if f1 is None:
        return 1
    dist_cm = max(abs(f1.x_cm - f0.x_cm), abs(f1.y_cm - f0.y_cm))
    hdg_drift = heading_delta_deg(f0.angle_deg, f1.angle_deg) if (f0.imu_valid and f1.imu_valid) else 0
    _assert_check(
        results,
        "D0020 20cm leg",
        dist_cm >= 10 and not f1.is_stuck,
        f"dXY=({f1.x_cm - f0.x_cm:+d},{f1.y_cm - f0.y_cm:+d})cm drift={hdg_drift:+d}deg D={f1.tof_mm}mm stuck={f1.is_stuck}",
    )
    return 0 if all(ok for _, ok, _ in results) else 1


def _run_arcade_check(client: CarWifiClient) -> int:
    print("\n=== Suite: arcade-check (^1234G7500 Lease) ===")
    f0 = _send_and_expect(client, "Z0000")
    if f0 is None:
        return 1
    if 0 < f0.tof_mm <= 400:
        print(f"[ABORT] Front obstacle too close ({f0.tof_mm}mm <= 400mm).", file=sys.stderr)
        return 2
    for _ in range(5):
        client.send("G7500")
        time.sleep(0.2)
    s_stop = client.current_seq() + 1
    client.send("S0000")
    f1 = client.wait_until_idle(timeout=4.0, min_seq=s_stop)
    if f1 is None:
        return 1
    print(f"  Result: XY=({f1.x_cm},{f1.y_cm})cm V={f1.vbat_v:.2f}V stuck={f1.is_stuck}")
    return 0 if not f1.is_stuck else 1


def monitor_bl_stages(
    client: CarWifiClient,
    start_cmd: Optional[str] = None,
    timeout: float = 95.0,
) -> Tuple[int, List[Tuple[int, float, int]]]:
    """
    Watches an autonomous Black-Line run and records (stage, duration_s, max_laps).
    Returns (exit_code, stage_history).
    """
    if start_cmd:
        client.send(start_cmd)

    history: List[Tuple[int, float, int]] = []
    cur_stage: Optional[int] = None
    stage_start = time.monotonic()
    stage_max_laps = 0
    last_seq = client.current_seq()
    deadline = time.monotonic() + timeout
    saw_active = False

    while time.monotonic() < deadline:
        f = client.wait_for_telemetry(timeout=0.5, min_seq=last_seq + 1)
        if f is None:
            continue
        last_seq = f.seq
        if f.is_bl_active:
            saw_active = True
        if cur_stage is None:
            cur_stage = f.bl_stage
            stage_start = time.monotonic()
            stage_max_laps = f.bl_laps
        elif f.bl_stage != cur_stage:
            dwell = time.monotonic() - stage_start
            history.append((cur_stage, dwell, stage_max_laps))
            name = BL_STAGE_NAMES.get(cur_stage, str(cur_stage))
            print(f"  [BL TRANSITION] B={cur_stage}({name}) dwelt {dwell:.2f}s (max laps={stage_max_laps}) -> B={f.bl_stage}({f.bl_stage_name})")
            cur_stage = f.bl_stage
            stage_start = time.monotonic()
            stage_max_laps = f.bl_laps
        else:
            if f.bl_laps > stage_max_laps:
                stage_max_laps = f.bl_laps

        if cur_stage == 7 or (saw_active and cur_stage == 0):
            dwell = time.monotonic() - stage_start
            history.append((cur_stage, dwell, stage_max_laps))
            print(f"\n=== Black-Line Summary (Final B={cur_stage} {BL_STAGE_NAMES.get(cur_stage, '')}, T={f.course_secs}s, L={f.bl_laps}) ===")
            for stg, dt, laps in history:
                sname = BL_STAGE_NAMES.get(stg, str(stg))
                pause_note = " [CHECK 10-20s PAUSE]" if stg in (2, 3, 5) and dt < 10.0 else ""
                print(f"  B={stg} ({sname:9s}): {dt:6.2f}s | max L={laps}{pause_note}")
            return (0, history)

    if cur_stage is not None:
        history.append((cur_stage, time.monotonic() - stage_start, stage_max_laps))
    print("[TIMEOUT] Black-Line monitor ended before B=7 (STOP).")
    return (1, history)


def _matches_expect(frame: TelemetryFrame, expect: Dict[str, Any]) -> Tuple[bool, str]:
    checks = {
        "angle_deg": frame.angle_deg,
        "tof_mm": frame.tof_mm,
        "vbat_cv": frame.vbat_cv,
        "x_cm": frame.x_cm,
        "y_cm": frame.y_cm,
        "flags": frame.flags,
        "bl_stage": frame.bl_stage,
        "bl_laps": frame.bl_laps,
        "course_secs": frame.course_secs,
        "arrived_pad": frame.arrived_pad,
        "tof_stop_mm": frame.tof_stop_mm,
        "tof_guard": frame.tof_guard,
        "is_stuck": frame.is_stuck,
        "is_moving": frame.is_moving,
        "imu_valid": frame.imu_valid,
    }
    mismatches: List[str] = []
    for k, want in expect.items():
        if k not in checks:
            mismatches.append(f"unknown key {k}")
        elif checks[k] != want:
            mismatches.append(f"{k}={checks[k]} != {want}")
    return (len(mismatches) == 0, "; ".join(mismatches) or "OK")


def _run_custom_steps(client: CarWifiClient, steps: List[Dict[str, Any]]) -> int:
    print(f"\n=== Custom Suite ({len(steps)} steps) ===")
    failures = 0
    for idx, step in enumerate(steps, 1):
        cmd = str(step["cmd"])
        wait_s = float(step.get("wait", 1.5))
        wait_idle = bool(step.get("wait_idle", False))
        expect = step.get("expect") or {}
        next_seq = client.current_seq() + 1
        client.send(cmd)
        if wait_idle:
            f = client.wait_until_idle(timeout=max(wait_s, 1.0), min_seq=next_seq)
        else:
            f = client.wait_for_telemetry(
                timeout=wait_s,
                min_seq=next_seq,
                predicate=(lambda fr: _matches_expect(fr, expect)[0]) if expect else None,
            )
            if wait_s > 0 and f is None:
                f = client.latest_frame()
        if expect:
            if f is None:
                print(f"  [FAIL] Step {idx} ({cmd}): no telemetry received")
                failures += 1
            else:
                ok, msg = _matches_expect(f, expect)
                print(f"  [{'PASS' if ok else 'FAIL'}] Step {idx} ({cmd}): {msg}")
                if not ok:
                    failures += 1
    return 0 if failures == 0 else 1


def parse_steps_spec(spec: str) -> List[Dict[str, Any]]:
    steps: List[Dict[str, Any]] = []
    for raw in spec.split(","):
        item = raw.strip()
        if not item:
            continue
        if ":" in item:
            cmd, w = item.split(":", 1)
            steps.append({"cmd": cmd.strip(), "wait": float(w.strip())})
        else:
            steps.append({"cmd": item, "wait": 1.5})
    return steps


def cmd_suite(args: argparse.Namespace) -> int:
    motion_presets = {"turn-check", "drive-check", "arcade-check"}
    needs_motion = (args.preset in motion_presets) or (
        args.preset == "bl-monitor" and bool(args.bl_cmd)
    )
    if needs_motion and not args.allow_motion:
        print(
            f"[SAFEGUARD] Refusing motion preset '{args.preset}' without --allow-motion.\n"
            f"            Clear the floor around the car and re-run with --allow-motion.",
            file=sys.stderr,
        )
        return 2

    host = resolve_host(args.host)
    client = CarWifiClient(
        host, args.port, args.pin, quiet=args.quiet, json_log_path=args.json_log
    )
    try:
        client.connect(timeout=args.connect_timeout)
        if args.steps:
            client.handshake_probe(retries=2, wait_each=1.2)
            return _run_custom_steps(client, parse_steps_spec(args.steps))
        if args.suite_file:
            with open(args.suite_file, "r", encoding="utf-8") as fh:
                steps = json.load(fh)
            client.handshake_probe(retries=2, wait_each=1.2)
            return _run_custom_steps(client, steps)

        preset = args.preset or "static-check"
        if preset == "static-check":
            return _run_static_check(client)
        if preset == "turn-check":
            return _run_turn_check(client)
        if preset == "drive-check":
            return _run_drive_check(client)
        if preset == "arcade-check":
            return _run_arcade_check(client)
        if preset == "bl-monitor":
            client.handshake_probe(retries=2, wait_each=1.2)
            rc, _ = monitor_bl_stages(client, start_cmd=args.bl_cmd, timeout=args.timeout)
            return rc
        raise ValueError(f"Unknown preset: {preset}")
    except KeyboardInterrupt:
        print("\n[INT] Suite interrupted -> sending Emergency Stop!", file=sys.stderr)
        client.emergency_stop()
        return 130
    finally:
        if args.estop_on_exit:
            client.emergency_stop()
            time.sleep(0.2)
        client.close()


def cmd_serial_diag(args: argparse.Namespace) -> int:
    try:
        import serial  # type: ignore
        import serial.tools.list_ports  # type: ignore
    except ImportError:
        print("[-] pyserial not installed. Run: pip install pyserial", file=sys.stderr)
        return 1

    if args.list_ports:
        ports = list(serial.tools.list_ports.comports())
        if not ports:
            print("No COM/serial ports detected.")
        for p in ports:
            print(f"  {p.device:10s} | {p.description}")
        return 0

    port = args.com
    if not port:
        for p in serial.tools.list_ports.comports():
            desc = (p.description or "").lower()
            if "msp" in desc or "application uart" in desc or "usb serial" in desc:
                port = p.device
                break
        if not port:
            print("[ERR] Could not auto-detect MSP430 COM port; pass --com COMx (use --list-ports).", file=sys.stderr)
            return 1

    print(f"[SERIAL] Opening {port} @ {args.baud} baud...")
    ser = serial.Serial(port, args.baud, timeout=0.25)
    try:
        time.sleep(0.15)
        ser.reset_input_buffer()
        cmd = args.cmd if args.cmd.endswith("\r\n") else f"{args.cmd}\r\n"
        ser.write(cmd.encode("ascii"))
        ser.flush()
        end_t = time.monotonic() + args.wait
        chunks: List[bytes] = []
        while time.monotonic() < end_t:
            waiting = ser.in_waiting
            if waiting:
                chunks.append(ser.read(waiting))
            else:
                time.sleep(0.05)
        out = b"".join(chunks).decode("ascii", errors="replace")
        print(out if out else "(no output)")
        return 0
    finally:
        ser.close()


def run_self_test() -> int:
    print("=== Running Wi-Fi HIL Runner Self-Test ===")
    assert normalize_command("R0090") == "^1234R0090"
    assert normalize_command("^1234S0000") == "^1234S0000"
    assert heading_delta_deg(350, 10) == 20
    assert heading_delta_deg(10, 350) == -20
    assert heading_delta_deg(0, 180) == 180

    n1 = parse_ntfy_line(
        '{"id":"abc","time":1700000000,"event":"message","message":"groovy wifi 10.0.0.191:8181 V:8.12V"}'
    )
    assert n1 is not None and n1.ssid == "groovy wifi" and n1.ip == "10.0.0.191" and n1.port == 8181

    f1 = parse_telemetry_line("#TEL A=175 D=9999 V=812 X=-12 Y=34 F=24 B=5 L=2 T=84 P=3 S=95", seq=1, ts_rel=0.5)
    assert f1 is not None and f1.imu_valid and f1.tof_guard and not f1.is_stuck
    assert f1.bl_stage == 5 and f1.bl_laps == 2 and f1.course_secs == 84 and f1.arrived_pad == 3 and f1.tof_stop_mm == 95
    assert "S=95" in f1.format_compact()

    state = {"angle": 90, "tof": 9999, "vbat": 810, "x": 4, "y": -8, "flags": 0x18, "b": 0, "l": 0, "t": 0, "p": 0, "s": 130}
    stop_srv = threading.Event()
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.bind(("127.0.0.1", 0))
    srv.listen(1)
    srv.settimeout(0.2)
    port = srv.getsockname()[1]

    def emit_tel(conn: socket.socket) -> None:
        line = (
            f"#TEL A={state['angle']} D={state['tof']} V={state['vbat']} "
            f"X={state['x']} Y={state['y']} F={state['flags']} "
            f"B={state['b']} L={state['l']} T={state['t']} P={state['p']} S={state['s']}\r\n"
        )
        conn.sendall(line.encode("ascii"))

    def mock_car() -> None:
        while not stop_srv.is_set():
            try:
                conn, _ = srv.accept()
            except socket.timeout:
                continue
            with conn:
                conn.settimeout(0.2)
                buf = ""
                while not stop_srv.is_set():
                    try:
                        data = conn.recv(1024)
                    except socket.timeout:
                        continue
                    if not data:
                        break
                    buf += data.decode("ascii", errors="replace")
                    while "\n" in buf:
                        line, buf = buf.split("\n", 1)
                        cmd = line.strip()
                        if cmd.startswith("^1234Z"):
                            state["x"] = 0
                            state["y"] = 0
                            state["flags"] &= ~FLAG_STUCK
                        elif cmd.startswith("^1234P"):
                            state["p"] = int(cmd[-1])
                            state["t"] += 1
                        elif cmd == "^1234T0000":
                            state["flags"] &= ~FLAG_TOF_GUARD
                        elif cmd == "^1234T0001":
                            state["flags"] |= FLAG_TOF_GUARD
                        elif cmd == "^1234T0002":
                            state["s"] = 91
                            state["flags"] |= FLAG_TOF_GUARD
                        elif cmd == "^1234T0003":
                            state["s"] = 130
                            state["flags"] |= FLAG_TOF_GUARD
                        elif cmd == "^1234X0000":
                            state["t"] = 0
                            state["p"] = 0
                        elif cmd.startswith("^1234I"):
                            for b_val, laps in ((1, 0), (2, 0), (5, 2), (7, 2)):
                                state["b"] = b_val
                                state["l"] = laps
                                emit_tel(conn)
                                time.sleep(0.05)
                            continue
                        emit_tel(conn)

    t = threading.Thread(target=mock_car, daemon=True)
    t.start()
    try:
        client = CarWifiClient("127.0.0.1", port=port, quiet=True)
        client.connect(timeout=2.0)
        rc_static = _run_static_check(client)
        assert rc_static == 0, f"static-check failed ({rc_static})"
        rc_steps = _run_custom_steps(
            client, parse_steps_spec("T0002:0.5,P0004:0.5,T0003:0.5,X0000:0.5")
        )
        assert rc_steps == 0
        latest = client.latest_frame()
        assert latest is not None and latest.tof_stop_mm == 130
        rc_bl, hist = monitor_bl_stages(client, start_cmd="^1234I2451", timeout=3.0)
        assert rc_bl == 0 and any(s == 7 for s, _, _ in hist)
        client.close()
    finally:
        stop_srv.set()
        t.join(timeout=1.0)
        srv.close()

    print("ALL SELF-TESTS PASSED")
    return 0


def _add_tcp_args(p: argparse.ArgumentParser) -> None:
    p.add_argument("--host", type=str, default=None, help="Car IPv4 address (auto-discovers via ntfy.sh if omitted)")
    p.add_argument("--port", type=int, default=DEFAULT_TCP_PORT, help=f"TCP server port (default {DEFAULT_TCP_PORT})")
    p.add_argument("--pin", type=str, default=DEFAULT_PIN, help=f"4-digit command PIN (default {DEFAULT_PIN})")
    p.add_argument("--connect-timeout", type=float, default=4.0, help="TCP connect timeout seconds")
    p.add_argument("--json-log", type=str, default=None, help="Optional JSONL telemetry capture path")
    p.add_argument("--quiet", action="store_true", help="Suppress live frame printing")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="ECE 306 Project 10 Wi-Fi HIL Test, Telemetry & Debug Runner"
    )
    parser.add_argument("--self-test", action="store_true", help="Run offline mock TCP self-tests and exit")
    sub = parser.add_subparsers(dest="command")

    p_disc = sub.add_parser("discover", help="Poll ntfy.sh for car Wi-Fi IP announcements")
    p_disc.add_argument("--since", type=str, default="12h", help="ntfy lookback window (e.g. 30m, 12h)")
    p_disc.add_argument("--timeout", type=float, default=5.0, help="HTTP timeout seconds")

    p_probe = sub.add_parser("probe", help="Connect, send ^1234?0000, and check sensor/battery health")
    _add_tcp_args(p_probe)

    p_mon = sub.add_parser("monitor", help="Stream decoded #TEL telemetry over Wi-Fi")
    _add_tcp_args(p_mon)
    p_mon.add_argument("--duration", type=float, default=15.0, help="Capture duration in seconds")
    p_mon.add_argument("--poll-interval", type=float, default=2.0, help="Send ?0000 if idle for N seconds (0=off)")

    p_send = sub.add_parser("send", help="Send one or more commands while streaming #TEL")
    _add_tcp_args(p_send)
    p_send.add_argument("commands", nargs="+", help="Commands (e.g. P0003 R0090 or ^1234S0000)")
    p_send.add_argument("--wait", type=float, default=1.5, help="Wait seconds after each command")
    p_send.add_argument("--wait-idle", action="store_true", help="Wait for MOVING/TURNING flags to clear instead of fixed sleep")
    p_send.add_argument("--estop-on-exit", action="store_true", help="Send ^1234S0000 before closing socket")

    p_suite = sub.add_parser("suite", help="Run a preset or custom command/assertion test suite")
    _add_tcp_args(p_suite)
    p_suite.add_argument(
        "--preset",
        choices=["static-check", "turn-check", "drive-check", "arcade-check", "bl-monitor"],
        default=None,
        help="Built-in HIL verification suite (default: static-check)",
    )
    p_suite.add_argument("--steps", type=str, default=None, help="Comma-separated CMD[:WAIT_S] sequence")
    p_suite.add_argument("--suite-file", type=str, default=None, help="JSON file of {cmd, wait, wait_idle, expect} steps")
    p_suite.add_argument("--bl-cmd", type=str, default=None, help="Optional ^1234I... command to launch BL under bl-monitor")
    p_suite.add_argument("--timeout", type=float, default=95.0, help="Max monitor timeout for bl-monitor (default 95s)")
    p_suite.add_argument("--allow-motion", action="store_true", help="Required safety flag for presets that move the car")
    p_suite.add_argument("--estop-on-exit", action="store_true", help="Send ^1234S0000 on exit")

    p_ser = sub.add_parser("serial-diag", help="Query MSP430 USB backchannel UART (^D, ^?, ^R, ^^)")
    p_ser.add_argument("--list-ports", action="store_true", help="List available COM ports")
    p_ser.add_argument("--com", type=str, default=None, help="COM port (e.g. COM5); auto-detects if omitted")
    p_ser.add_argument("--baud", type=int, default=DEFAULT_SERIAL_BAUD, help=f"Baud rate (default {DEFAULT_SERIAL_BAUD})")
    p_ser.add_argument("--cmd", type=str, default="^D", help="UART diagnostic command (default ^D)")
    p_ser.add_argument("--wait", type=float, default=1.0, help="Read window in seconds")

    return parser


def main(argv: Optional[List[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.self_test:
        return run_self_test()
    if args.command == "discover":
        return cmd_discover(args)
    if args.command == "probe":
        return cmd_probe(args)
    if args.command == "monitor":
        return cmd_monitor(args)
    if args.command == "send":
        return cmd_send(args)
    if args.command == "suite":
        return cmd_suite(args)
    if args.command == "serial-diag":
        return cmd_serial_diag(args)
    parser.print_help()
    return 0


if __name__ == "__main__":
    sys.exit(main())
