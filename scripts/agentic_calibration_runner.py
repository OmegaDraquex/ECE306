#!/usr/bin/env python3
"""
==============================================================================
Agentic Calibration & Closed-Loop Motion Runner
Target Architecture: MSP430FR2355 ECE 306 Robot Car
Description:
  Automated test runner that communicates with the physical car over either:
    1) USB Backchannel Serial (/dev/cu.usbmodem1103 @ 115,200 baud)
    2) ESP32 Wi-Fi TCP Socket (e.g. 10.153.15.232:8181 or home IP)

  Features:
    - Motor Vmin Discovery (^V)
    - Autonomous Straight-Line 3s Forward / 3s Reverse PWM Trim Optimization (^T)
    - Closed-Loop In-Place Precision Turns (^K T<deg>)
    - Precision Distance Moves with Heading Lock (^K D<cm>)
    - VL53L0X Target Obstacle Accuracy Test (^L)
    - Full Diagnostic Dump (^D) and Power Telemetry (^P)
==============================================================================
"""

import sys
import time
import socket
import argparse

class RobotConnection:
    def __init__(self, port=None, baud=115200, host=None, tcp_port=8181, timeout=12.0):
        self.port = port
        self.baud = baud
        self.host = host
        self.tcp_port = tcp_port
        self.timeout = timeout
        self.ser = None
        self.sock = None

    def connect(self):
        if self.host:
            print(f"[*] Connecting via TCP Socket to {self.host}:{self.tcp_port}...")
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.sock.settimeout(self.timeout)
            self.sock.connect((self.host, self.tcp_port))
            print(f"[+] Connected to Robot Car over Wi-Fi ({self.host}:{self.tcp_port})")
        else:
            try:
                import serial
            except ImportError:
                print("[-] pyserial not found. Please run: pip install pyserial")
                sys.exit(1)
            port_to_use = self.port if self.port else "/dev/cu.usbmodem1103"
            print(f"[*] Connecting via Serial to {port_to_use} at {self.baud} baud...")
            self.ser = serial.Serial(port_to_use, self.baud, timeout=self.timeout)
            time.sleep(0.2)
            self.ser.reset_input_buffer()
            print(f"[+] Connected to Robot Car over Serial ({port_to_use})")

    def send_command(self, cmd_str):
        if not cmd_str.endswith("\r\n"):
            cmd_str += "\r\n"
        if self.sock:
            self.sock.sendall(cmd_str.encode("ascii"))
        elif self.ser:
            self.ser.write(cmd_str.encode("ascii"))
            self.ser.flush()

    def read_stream_until(self, end_marker, max_wait_sec=15.0):
        start_time = time.time()
        buf = ""
        while time.time() - start_time < max_wait_sec:
            chunk = ""
            if self.sock:
                try:
                    data = self.sock.recv(1024)
                    if data:
                        chunk = data.decode("ascii", errors="replace")
                except socket.timeout:
                    pass
            elif self.ser:
                if self.ser.in_waiting > 0:
                    data = self.ser.read(self.ser.in_waiting)
                    chunk = data.decode("ascii", errors="replace")
                else:
                    time.sleep(0.05)
            if chunk:
                sys.stdout.write(chunk)
                sys.stdout.flush()
                buf += chunk
                if end_marker in buf:
                    break
        return buf

    def close(self):
        if self.sock:
            self.sock.close()
        if self.ser:
            self.ser.close()

def main():
    parser = argparse.ArgumentParser(description="ECE 306 Robot Car Agentic Calibration Runner")
    parser.add_argument("--port", type=str, default=None, help="Serial port (e.g. /dev/cu.usbmodem1103)")
    parser.add_argument("--host", type=str, default=None, help="Wi-Fi IP Address (e.g. 10.153.15.232)")
    parser.add_argument("--tcp-port", type=int, default=8181, help="Wi-Fi TCP Port (default 8181)")
    parser.add_argument("--test", type=str, required=True, 
                        choices=["vmin", "trim", "turn", "dist", "tof", "diag", "power"],
                        help="Calibration / Test routine to execute")
    parser.add_argument("--speed", type=int, default=80, help="Speed percentage (for trim/dist, default 80)")
    parser.add_argument("--angle", type=int, default=90, help="Target turn angle in degrees (+CW, -CCW)")
    parser.add_argument("--distance", type=int, default=50, help="Target distance in cm (default 50)")
    args = parser.parse_args()

    conn = RobotConnection(port=args.port, host=args.host, tcp_port=args.tcp_port)
    conn.connect()

    try:
        if args.test == "vmin":
            print("\n[+] Triggering Tabletop Motor Vmin Discovery (^V)...")
            conn.send_command("^V")
            conn.read_stream_until("MOTOR VMIN DISCOVERY COMPLETE", max_wait_sec=25.0)

        elif args.test == "trim":
            print(f"\n[+] Triggering Autonomous Straight-Line PWM Trim Optimization at {args.speed}% (^T {args.speed})...")
            conn.send_command(f"^T {args.speed}")
            conn.read_stream_until("STRAIGHT-LINE TRIM OPTIMIZATION COMPLETE", max_wait_sec=40.0)

        elif args.test == "turn":
            print(f"\n[+] Triggering Precision Turn to {args.angle} degrees (^K T{args.angle})...")
            conn.send_command(f"^K T{args.angle}")
            conn.read_stream_until("TURN_DONE", max_wait_sec=10.0)

        elif args.test == "dist":
            print(f"\n[+] Triggering Precision Distance {args.distance} cm (^K D{args.distance})...")
            conn.send_command(f"^K D{args.distance}")
            conn.read_stream_until("DRIVE_DONE", max_wait_sec=15.0)

        elif args.test == "tof":
            print("\n[+] Triggering VL53L0X Target Obstacle Accuracy Test (^L)...")
            conn.send_command("^L")
            conn.read_stream_until("TOF FINAL DIST", max_wait_sec=10.0)

        elif args.test == "diag":
            print("\n[+] Querying Full System & Sensor Diagnostics (^D)...")
            conn.send_command("^D")
            conn.read_stream_until("]", max_wait_sec=5.0)

        elif args.test == "power":
            print("\n[+] Querying Voltage & Analog Pin Rail Telemetry (^P)...")
            conn.send_command("^P")
            conn.read_stream_until("\r\n", max_wait_sec=5.0)

    finally:
        conn.close()
        print("\n[*] Session completed.")

if __name__ == "__main__":
    main()
