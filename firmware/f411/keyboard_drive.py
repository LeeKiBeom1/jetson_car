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
def open_ssh(host, mapping=False, localization=None):
    integrated = mapping or localization is not None
    program = ("python3 -B ~/jetson_car/jetson/launch/jetson_car.launch.py --session"
               if integrated else
               "~/jetson_car/jetson/install/stm32_bridge/lib/stm32_bridge/keyboard_relay")
    if localization is not None:
        program += " --localization " + localization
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
                deadline = time.monotonic() + (195 if localization else 45)
                while time.monotonic() < deadline:
                    if b"READY" in link.read_lines(0.25):
                        break
                    if process.poll() is not None:
                        raise RuntimeError(f"SSH session ended with status {process.returncode}")
                else:
                    raise TimeoutError("No mapping/localization relay response." if integrated else
                                       "No relay response. Start serial_bridge on the Jetson.")
                yield link
            finally:
                try:
                    local.shutdown(socket.SHUT_WR)
                except OSError:
                    pass
                try:
                    process.wait(timeout=25 if integrated else 2)
                except subprocess.TimeoutExpired:
                    process.terminate()
                    process.wait(timeout=2)



def run_navigation_ssh(host, map_name):
    command = (
        "source /opt/ros/jazzy/setup.bash && "
        "source ~/jetson_car/jetson/install/setup.bash && "
        "exec python3 -B ~/jetson_car/jetson/launch/jetson_car.launch.py --session --navigation " + map_name
    )
    with subprocess.Popen(
        ["ssh", "-T", "-o", "StrictHostKeyChecking=yes", "-o", "ConnectTimeout=5",
         "-o", "ServerAliveInterval=2", "-o", "ServerAliveCountMax=2", host, command],
        stdin=subprocess.PIPE,
    ) as process:
        try:
            while process.poll() is None:
                process.stdin.write(b"KEEP\n")
                process.stdin.flush()
                time.sleep(0.2)
            return process.returncode
        except BrokenPipeError:
            return process.wait(timeout=25)
        finally:
            try:
                process.stdin.close()
            except OSError:
                pass
            try:
                process.wait(timeout=25)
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
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--mapping", action="store_true", help="Start and stop the mapping stack with the driving window")
    mode.add_argument("--localization", metavar="MAP", help="Load a saved map and start localization")
    mode.add_argument("--navigation", metavar="MAP", help="Start Nav2 goal navigation with a saved map")
    mode.add_argument("--save-map", metavar="MAP", help="Save the running mapping session to the Jetson")
    args = parser.parse_args()
    if (args.mapping or args.localization is not None or args.navigation is not None or args.save_map is not None) and not args.ssh:
        parser.error("Mapping, localization, navigation and map saving require --ssh")
    map_name = next((name for name in (args.localization, args.navigation, args.save_map) if name is not None), None)
    if map_name is not None and not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]*", map_name):
        parser.error("Map name must contain only letters, numbers, underscores or hyphens")
    if args.ssh and not re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_.-]*@[A-Za-z0-9][A-Za-z0-9.-]*", args.ssh):
        parser.error("--ssh expects USER@HOST")
    window = Path(__file__).with_name("KeyboardDrive.swift")
    try:
        if args.navigation:
            return run_navigation_ssh(args.ssh, args.navigation)
        if args.save_map:
            command = (
                "source /opt/ros/jazzy/setup.bash && "
                "source ~/jetson_car/jetson/install/setup.bash && "
                "exec python3 -B ~/jetson_car/jetson/launch/jetson_car.launch.py --save-map " + args.save_map
            )
            return subprocess.call(["ssh", "-T", "-o", "StrictHostKeyChecking=yes", "-o",
                                    "ConnectTimeout=5", args.ssh, command])
        if args.ssh:
            with open_ssh(args.ssh, args.mapping, args.localization) as link:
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
