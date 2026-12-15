#!/usr/bin/env python3
"""Keep the ESP32's USB serial port open and pass commands to it.

Opening the port again (pio monitor, miniterm, a new script) can pulse
DTR/RTS and reset the ESP32. With the servo calibration tool a reset turns
every servo off, and an assembled arm drops. This bridge opens the port once,
with DTR/RTS held low, and then:

  - every line written to the FIFO (default ~/fw/cal.in) goes to the ESP32,
  - everything the ESP32 prints is appended to the log (default ~/fw/cal.log).

Usage on the Pi:
    python3 serial_bridge.py [--port /dev/ttyUSB0] [--fifo ~/fw/cal.in] [--log ~/fw/cal.log]
    echo "s" > ~/fw/cal.in        # send a command
    tail -f ~/fw/cal.log          # watch the replies

Needs pyserial (pip install pyserial).
"""
import argparse
import os
import select
import time

import serial


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--fifo", default=os.path.expanduser("~/fw/cal.in"))
    ap.add_argument("--log", default=os.path.expanduser("~/fw/cal.log"))
    args = ap.parse_args()

    if not os.path.exists(args.fifo):
        os.mkfifo(args.fifo)

    ser = serial.Serial()
    ser.port = args.port
    ser.baudrate = args.baud
    ser.timeout = 0
    ser.dtr = False  # set before open(): no reset pulse when the port opens
    ser.rts = False
    ser.open()

    # O_RDWR keeps the FIFO open even when no writer is attached, so select()
    # does not spin on EOF between commands.
    fifo = os.open(args.fifo, os.O_RDWR | os.O_NONBLOCK)
    pending = b""
    with open(args.log, "ab", buffering=0) as log:
        log.write(f"\n--- bridge started {time.strftime('%H:%M:%S')} on {args.port}\n".encode())
        while True:
            ready, _, _ = select.select([ser.fileno(), fifo], [], [], 1.0)
            if ser.fileno() in ready:
                data = ser.read(4096)
                if data:
                    log.write(data)
            if fifo in ready:
                pending += os.read(fifo, 4096)
                while b"\n" in pending:
                    line, pending = pending.split(b"\n", 1)
                    line = line.strip()
                    if line:
                        log.write(b">> " + line + b"\n")
                        ser.write(line + b"\n")


if __name__ == "__main__":
    main()
