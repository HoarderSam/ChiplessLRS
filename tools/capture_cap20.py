#!/usr/bin/env python3
"""Capture a CAP20 snapshot from the ESP-SDR UART protocol.

Example (Windows PowerShell, with the PlatformIO monitor closed):

    py -m pip install pyserial
    py tools/capture_cap20.py --port COM69 --output cap20.bin

By default the script sends only ``CAP20 16380 6`` with CR.  Use ``--setup``
to send FREQ/LPF/GAIN setup commands first.  It reads the ASCII DATA header,
then reads exactly the packed-IQ10 payload length.  It saves the payload even
when the CRC does not match, so a bad capture can be inspected afterwards.
"""

import argparse
import re
import sys
import time
import zlib
from pathlib import Path

try:
    import serial
except ImportError:
    serial = None


DATA_HEADER = re.compile(rb"DATA\s+(\d+)\s+([0-9A-Fa-f]{8})\s+(\d+)")


class SerialReader:
    """Buffered binary reader; text lines and payload bytes share one buffer."""

    def __init__(self, ser):
        self.ser = ser
        self.buffer = bytearray()

    def clear(self):
        self.buffer.clear()

    def _fill(self, deadline):
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError("timed out waiting for UART data")
        self.ser.timeout = min(0.1, remaining)
        chunk = self.ser.read(4096)
        if chunk:
            self.buffer.extend(chunk)

    def read_line(self, deadline):
        """Read one LF-terminated response line, removing a trailing CR."""
        while True:
            index = self.buffer.find(b"\n")
            if index >= 0:
                line = bytes(self.buffer[:index])
                del self.buffer[: index + 1]
                return line.rstrip(b"\r")
            self._fill(deadline)

    def read_exact(self, size, deadline):
        while len(self.buffer) < size:
            self._fill(deadline)
        result = bytes(self.buffer[:size])
        del self.buffer[:size]
        return result


def send_and_expect_ok(ser, reader, command, timeout):
    data = command.encode("ascii") + b"\r"
    if ser.write(data) != len(data):
        raise OSError("short UART write for " + command)
    ser.flush()
    deadline = time.monotonic() + timeout
    while True:
        line = reader.read_line(deadline)
        if not line:
            continue
        if line == b"OK":
            return
        if line.startswith(b"ERR"):
            raise RuntimeError(line.decode("ascii", errors="replace"))
        # Boot messages and other informational lines are harmless here.


def wait_for_data_header(reader, timeout):
    deadline = time.monotonic() + timeout
    while True:
        line = reader.read_line(deadline)
        if not line:
            continue
        if line.startswith(b"ERR"):
            raise RuntimeError(line.decode("ascii", errors="replace"))
        if line.startswith(b"DATA"):
            match = DATA_HEADER.fullmatch(line)
            if not match:
                raise RuntimeError(
                    "malformed DATA header: " + line.decode("ascii", errors="replace")
                )
            return int(match.group(1)), int(match.group(2), 16), int(match.group(3))
        # Ignore boot messages and other informational lines while waiting.


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="COM69", help="serial port (default: COM69)")
    parser.add_argument("--baud", type=int, default=115200, help="UART baud (default: 115200)")
    parser.add_argument("--frequency", type=int, default=2441, help="RX frequency in MHz")
    parser.add_argument("--samples", type=int, default=16380, help="number of IQ pairs")
    parser.add_argument("--rate", type=int, choices=(0, 1, 6), default=6, help="capture rate code")
    parser.add_argument("--output", default="cap20.bin", help="output payload file")
    parser.add_argument("--timeout", type=float, default=20.0, help="timeout per UART phase in seconds")
    parser.add_argument("--settle", type=float, default=1.0, help="delay after opening the port")
    parser.add_argument("--setup", action="store_true", help="send FREQ/LPF/GAIN setup before capture")
    args = parser.parse_args(argv)
    if not 256 <= args.samples <= 16380:
        parser.error("--samples must be between 256 and 16380")
    if args.timeout <= 0 or args.settle < 0:
        parser.error("--timeout must be positive and --settle must be non-negative")
    return args


def main(argv=None):
    args = parse_args(argv)
    if serial is None:
        print("pyserial is required: py -m pip install pyserial", file=sys.stderr)
        return 1

    try:
        with serial.Serial(
            port=args.port,
            baudrate=args.baud,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0.1,
            write_timeout=2,
            dsrdtr=False,
            rtscts=False,
            xonxoff=False,
        ) as ser:
            reader = SerialReader(ser)
            time.sleep(args.settle)
            ser.reset_input_buffer()
            reader.clear()

            if args.setup:
                for command in (
                    f"FREQ {args.frequency}",
                    "LPF AUTO",
                    "GAIN HARDWARE",
                ):
                    send_and_expect_ok(ser, reader, command, args.timeout)
                ser.reset_input_buffer()
                reader.clear()

            command = f"CAP20 {args.samples} {args.rate}"
            data = command.encode("ascii") + b"\r"
            if ser.write(data) != len(data):
                raise OSError("short UART write for " + command)
            ser.flush()

            count, expected_crc, elapsed_us = wait_for_data_header(reader, args.timeout)
            if count != args.samples:
                raise RuntimeError(f"expected {args.samples} samples, received header for {count}")
            payload_size = (count * 20 + 7) // 8
            payload = reader.read_exact(payload_size, time.monotonic() + args.timeout)

            output = Path(args.output)
            output.parent.mkdir(parents=True, exist_ok=True)
            output.write_bytes(payload)
            actual_crc = zlib.crc32(payload) & 0xFFFFFFFF
            matches = actual_crc == expected_crc

            print(f"header: samples={count} crc={expected_crc:08x} us={elapsed_us}")
            print(f"saved {len(payload)} bytes to {output}")
            print(f"calculated CRC32={actual_crc:08x} match={matches}")
            if not matches:
                print("CRC mismatch; inspect the saved payload and UART connection", file=sys.stderr)
                return 2
            return 0
    except Exception as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
