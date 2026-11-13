#!/usr/bin/env python3
"""Build/send the Sprint 1 one-object packet, using only Python's standard library.

Without a transport flag, print the exact packet for a terminal/app. --serial
opens the Nano's POSIX virtual COM port at 115200 and asserts DTR. --listen
accepts an ESP-AT TCP passthrough client, sends once, and waits for its reply.
No accepted packet starts the motors.
"""

import argparse
import binascii
import os
import select
import socket
import sys
import time


def make_packet(sequence, x_mm, y_mm, target_x_mm, target_y_mm, corrupt=False):
    values = (sequence, x_mm, y_mm, target_x_mm, target_y_mm)
    for value, limit in zip(values, (65535, 1016, 762, 1016, 762)):
        if not 0 <= value <= limit:
            raise ValueError(f"value {value} outside 0..{limit}")
    body = ("TASK,1," + ",".join(str(v) for v in values)).encode("ascii")
    crc = binascii.crc_hqx(body, 0xFFFF) ^ int(corrupt)
    return b"@" + body + f"*{crc:04X}\n".encode("ascii")


def await_reply(reader, sequence, corrupt, timeout):
    deadline = time.monotonic() + timeout
    pending = bytearray()
    expected = b"NAK" if corrupt else f"ACK,{sequence}".encode("ascii")
    while time.monotonic() < deadline:
        data = reader(max(0, deadline - time.monotonic()))
        if not data:
            continue
        pending.extend(data)
        while b"\n" in pending:
            line, _, remaining = pending.partition(b"\n")
            pending[:] = remaining
            line = line.rstrip(b"\r")
            if line.startswith((b"ACK,", b"NAK")):
                print(line.decode("ascii", errors="replace"))
                if line != expected:
                    raise RuntimeError(f"expected {expected.decode()}, received {line!r}")
                return
        if len(pending) > 4096:
            pending.clear()
    raise TimeoutError("no matching ACK/NAK before timeout")


def serial_send(path, packet, sequence, corrupt, timeout):
    import fcntl
    import struct
    import termios
    import tty

    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    original = None
    try:
        original = termios.tcgetattr(fd)
        tty.setraw(fd, termios.TCSANOW)
        settings = termios.tcgetattr(fd)
        settings[2] |= termios.CLOCAL | termios.CREAD
        settings[4] = termios.B115200
        settings[5] = termios.B115200
        termios.tcsetattr(fd, termios.TCSANOW, settings)
        fcntl.ioctl(fd, termios.TIOCMBIS, struct.pack("I", termios.TIOCM_DTR))
        termios.tcflush(fd, termios.TCIFLUSH)
        deadline = time.monotonic() + timeout
        remaining = memoryview(packet)
        while remaining:
            wait = deadline - time.monotonic()
            if wait <= 0 or not select.select([], [fd], [], wait)[1]:
                raise TimeoutError("serial write timed out")
            remaining = remaining[os.write(fd, remaining):]

        def read(wait):
            return os.read(fd, 1024) if select.select([fd], [], [], wait)[0] else b""

        await_reply(read, sequence, corrupt, timeout)
    finally:
        if original is not None:
            termios.tcsetattr(fd, termios.TCSANOW, original)
        os.close(fd)


def listen_send(host, port, packet, sequence, corrupt, timeout):
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server:
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind((host, port))
        server.listen(1)
        server.settimeout(timeout)
        print(f"Waiting for ESP-AT TCP client on {host}:{port}", file=sys.stderr)
        connection, _ = server.accept()
        with connection:
            connection.settimeout(timeout)
            connection.sendall(packet)

            def read(wait):
                connection.settimeout(wait)
                data = connection.recv(1024)
                if not data:
                    raise ConnectionError("ESP-AT connection closed before reply")
                return data

            await_reply(read, sequence, corrupt, timeout)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("x", type=int, help="object x in mm (0..1016)")
    parser.add_argument("y", type=int, help="object y in mm (0..762)")
    parser.add_argument("target_x", type=int, help="target x in mm (0..1016)")
    parser.add_argument("target_y", type=int, help="target y in mm (0..762)")
    parser.add_argument("--sequence", type=int, default=1)
    parser.add_argument("--corrupt", action="store_true", help="flip one CRC bit; expect NAK")
    transport = parser.add_mutually_exclusive_group()
    transport.add_argument("--serial", metavar="DEVICE")
    transport.add_argument("--listen", type=int, metavar="PORT")
    parser.add_argument("--host", default="0.0.0.0", help="TCP listen address")
    parser.add_argument("--timeout", type=float, default=30.0)
    args = parser.parse_args()
    if args.timeout <= 0:
        parser.error("--timeout must be positive")
    if args.listen is not None and not 1 <= args.listen <= 65535:
        parser.error("--listen must be a port from 1 to 65535")
    try:
        packet = make_packet(args.sequence, args.x, args.y, args.target_x, args.target_y, args.corrupt)
        if args.serial:
            serial_send(args.serial, packet, args.sequence, args.corrupt, args.timeout)
        elif args.listen:
            listen_send(args.host, args.listen, packet, args.sequence, args.corrupt, args.timeout)
        else:
            sys.stdout.buffer.write(packet)
    except (OSError, ValueError, RuntimeError) as error:
        parser.exit(1, f"error: {error}\n")


if __name__ == "__main__":
    main()
