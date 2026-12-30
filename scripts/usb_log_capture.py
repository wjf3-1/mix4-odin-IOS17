#!/usr/bin/env python3
"""Capture live kernel + userspace log stream from MIX 4 over USB CDC-ECM (UDP :5140)."""
import socket
import sys
from pathlib import Path

OUT_LOG = Path("/home/wjf/.gemini/antigravity/scratch/odin-ios/out-boot/usb_live.log")

def main() -> None:
    OUT_LOG.parent.mkdir(parents=True, exist_ok=True)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", 5140))
    print(f"[usb-log] Listening on 0.0.0.0:5140 -> {OUT_LOG}", flush=True)
    with OUT_LOG.open("wb") as f:
        while True:
            data, addr = sock.recvfrom(4096)
            f.write(data)
            f.flush()
            sys.stdout.buffer.write(data)
            sys.stdout.buffer.flush()

if __name__ == "__main__":
    main()
