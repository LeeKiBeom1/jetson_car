#!/usr/bin/env python3
"""Check the F411 serial connection over a USB serial port on Jetson or macOS."""

import argparse
from contextlib import contextmanager
import os
import select
import sys
import termios
import time
import tty


REPLY_TIMEOUT = 1.0


@contextmanager
def open_serial(path):
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        saved = termios.tcgetattr(fd)
        try:
            tty.setraw(fd, termios.TCSANOW)
            settings = termios.tcgetattr(fd)
            settings[0] &= ~(termios.IXON | termios.IXOFF | termios.IXANY)
            settings[2] |= termios.CLOCAL | termios.CREAD
            settings[2] &= ~getattr(termios, "CRTSCTS", 0)
            settings[4] = settings[5] = termios.B115200
            termios.tcsetattr(fd, termios.TCSAFLUSH, settings)
            yield SerialLink(fd)
        finally:
            termios.tcsetattr(fd, termios.TCSANOW, saved)
    finally:
        os.close(fd)


class SerialLink:
    def __init__(self, fd):
        self.fd = fd
        self.buffer = bytearray()

    def send(self, command):
        remaining = memoryview((command + "\r\n").encode("ascii"))
        deadline = time.monotonic() + REPLY_TIMEOUT
        while remaining:
            timeout = max(0.0, deadline - time.monotonic())
            if not select.select([], [self.fd], [], timeout)[1]:
                raise TimeoutError(f"Could not send {command}")
            try:
                remaining = remaining[os.write(self.fd, remaining):]
            except BlockingIOError:
                if time.monotonic() >= deadline:
                    raise TimeoutError(f"Could not send {command}") from None

    def read_lines(self, timeout):
        if not select.select([self.fd], [], [], timeout)[0]:
            return []
        try:
            chunk = os.read(self.fd, 4096)
        except BlockingIOError:
            return []
        if not chunk:
            raise OSError("The serial device disconnected")

        lines = (self.buffer + chunk).split(b"\n")
        self.buffer = lines.pop()
        if len(self.buffer) > 4096:
            self.buffer.clear()
        return [line.rstrip(b"\r") for line in lines]

    def request(self, command, response):
        self.send(command)
        deadline = time.monotonic() + REPLY_TIMEOUT
        while time.monotonic() < deadline:
            for line in self.read_lines(max(0.0, deadline - time.monotonic())):
                if line == response.encode("ascii"):
                    print(f"{command} -> {response}", flush=True)
                    return
                if command != "STOP" and line.startswith(b"ERR "):
                    raise RuntimeError(line.decode("ascii", errors="replace"))
        raise TimeoutError(f"No {response} reply to {command}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="USB serial device, e.g. /dev/ttyACM0")
    args = parser.parse_args()

    try:
        with open_serial(args.port) as link:
            link.request("PING", "PONG")
    except KeyboardInterrupt:
        return 130
    except (OSError, RuntimeError, termios.error) as error:
        print(f"Serial test: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
