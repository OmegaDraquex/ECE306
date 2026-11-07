#!/usr/bin/env python3
"""
Roomba Vector Map Visualizer
Listens to live 10 Hz vector packets from the car over TCP (port 8181) or USB UART,
and renders a 2D floorplan trajectory map showing the path, bumps, and headings.
"""

import socket
import sys
import re
import math
import matplotlib.pyplot as plt

def parse_packet(line):
    # #MAP,T=12,X=15,Y=42,H=180,EV=0
    m = re.search(r"#MAP,T=(\d+),X=(-?\d+),Y=(-?\d+),H=(-?\d+),EV=(\d+)", line)
    if m:
        return {
            "t": int(m.group(1)),
            "x": int(m.group(2)),
            "y": int(m.group(3)),
            "h": int(m.group(4)),
            "ev": int(m.group(5))
        }
    return None

def listen_tcp(ip="10.0.0.191", port=8181):
    print(f"Connecting to Car TCP server at {ip}:{port}...")
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.connect((ip, port))
    print("Connected! Listening for #MAP vector packets...")
    points = []
    bumps = []
    
    try:
        buffer = ""
        while True:
            data = s.recv(1024).decode("ascii", errors="replace")
            if not data:
                break
            buffer += data
            lines = buffer.split("\r\n")
            buffer = lines[-1]
            for line in lines[:-1]:
                pkt = parse_packet(line)
                if pkt:
                    print(f"[{pkt['t']/10:.1f}s] X={pkt['x']}cm, Y={pkt['y']}cm, H={pkt['h']} deg, EV={pkt['ev']}")
                    points.append((pkt['x'], pkt['y'], pkt['h']))
                    if pkt['ev'] == 1:
                        bumps.append((pkt['x'], pkt['y']))
                    if pkt['ev'] == 99:
                        print("Run completed!")
                        break
            if points and points[-1][0] and pkt and pkt['ev'] == 99:
                break
    except KeyboardInterrupt:
        print("Stopping capture on user interrupt...")
    finally:
        s.close()

    if points:
        xs = [p[0] for p in points]
        ys = [p[1] for p in points]
        plt.figure(figsize=(8, 8))
        plt.plot(xs, ys, "-b", label="Roomba Trajectory")
        plt.plot(xs[0], ys[0], "go", markersize=10, label="Start Origin")
        plt.plot(xs[-1], ys[-1], "mo", markersize=10, label="End Point")
        if bumps:
            bx = [b[0] for b in bumps]
            by = [b[1] for b in bumps]
            plt.plot(bx, by, "rx", markersize=12, label="Wall Bump Detour")
        plt.title("15-Second Roomba Autonomous Vector Map")
        plt.xlabel("X Displacement (cm)")
        plt.ylabel("Y Displacement (cm)")
        plt.grid(True)
        plt.axis("equal")
        plt.legend()
        out_png = "roomba_trajectory_map.png"
        plt.savefig(out_png)
        print(f"Trajectory map saved to {out_png}!")

if __name__ == "__main__":
    ip = sys.argv[1] if len(sys.argv) > 1 else "10.0.0.191"
    listen_tcp(ip)
