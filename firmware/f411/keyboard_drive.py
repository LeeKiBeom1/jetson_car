#!/usr/bin/python3
"""Open the macOS keyboard driving window over USB or SSH."""

import argparse
from contextlib import contextmanager
from pathlib import Path
import re
import socket
import subprocess
import sys
import termios
import time

from serial_drive_test import SerialLink, open_serial


@contextmanager
def open_ssh(host, mapping=False):
    program = ("python3 -B ~/jetson_car/jetson/launch/jetson_car.launch.py --session"
               if mapping else
               "~/jetson_car/jetson/install/stm32_bridge/lib/stm32_bridge/keyboard_relay")
    command = (
        "source /opt/ros/jazzy/setup.bash && "
        "source ~/jetson_car/jetson/install/setup.bash && "
        "exec " + program
    )
    local, remote = socket.socketpair()
    with local, remote:
        local.setblocking(False)
        with subprocess.Popen(
            ["ssh", "-T", "-o", "StrictHostKeyChecking=yes", "-o", "ConnectTimeout=5",
             "-o", "ServerAliveInterval=2", "-o", "ServerAliveCountMax=2", host, command],
            stdin=remote, stdout=remote,
        ) as process:
            remote.close()
            link = SerialLink(local.fileno())
            try:
                deadline = time.monotonic() + 45
                while time.monotonic() < deadline:
                    if b"READY" in link.read_lines(0.25):
                        break
                else:
                    raise TimeoutError("No mapping/relay response." if mapping else
                                       "No relay response. Start serial_bridge on the Jetson.")
                yield link
            finally:
                try:
                    local.shutdown(socket.SHUT_WR)
                except OSError:
                    pass
                try:
                    process.wait(timeout=25 if mapping else 2)
                except subprocess.TimeoutExpired:
                    process.terminate()
                    process.wait(timeout=2)


def run_window(link, window):
    try:
        return subprocess.call(["/usr/bin/swift", str(window), str(link.fd)],
                               pass_fds=(link.fd,))
    finally:
        link.send("STOP")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    connection = parser.add_mutually_exclusive_group(required=True)
    connection.add_argument("port", nargs="?", help="ST-LINK USB serial device")
    connection.add_argument("--ssh", metavar="USER@HOST", help="Jetson SSH destination")
    parser.add_argument("--mapping", action="store_true", help="Start and stop the mapping stack with the driving window")
    args = parser.parse_args()
    if args.mapping and not args.ssh:
        parser.error("--mapping requires --ssh")
    if args.ssh and not re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_.-]*@[A-Za-z0-9][A-Za-z0-9.-]*", args.ssh):
        parser.error("--ssh expects USER@HOST")
    window = Path(__file__).with_name("KeyboardDrive.swift")
    try:
        if args.ssh:
            with open_ssh(args.ssh, args.mapping) as link:
                return run_window(link, window)
        with open_serial(args.port) as link:
            link.request("PING", "PONG")
            link.request("STOP", "OK STOP")
            return run_window(link, window)
    except KeyboardInterrupt:
        return 130
    except (OSError, RuntimeError, termios.error) as error:
        print(error, file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
