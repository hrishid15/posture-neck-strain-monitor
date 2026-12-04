#!/usr/bin/env python3
"""Show what the collar board prints on its debug uart (J6, 115200 baud).

usage: tools/monitor.py [port] [--seconds N] [--send KEYS]

Keys you type are sent to the board (m = motor, s = i2c scan, h = help).
Ctrl-C quits. Close this before flashing, the port can only be open once.
Uses only the standard library, no pyserial needed.
"""
import glob
import os
import select
import sys
import termios
import time
import tty


def find_port():
    for pattern in ("/dev/cu.usbserial*", "/dev/cu.PL2303*", "/dev/cu.usbmodem*",
                    "/dev/cu.SLAB_USBtoUART*", "/dev/cu.wchusbserial*"):
        ports = sorted(glob.glob(pattern))
        if ports:
            return ports[0]
    return None


def open_port(path):
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    # raw 115200 8N1, no flow control
    attrs[0] = 0
    attrs[1] = 0
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    attrs[3] = 0
    attrs[4] = termios.B115200
    attrs[5] = termios.B115200
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    termios.tcflush(fd, termios.TCIOFLUSH)
    return fd


def main():
    args = sys.argv[1:]
    seconds = None
    send = None
    port = None
    while args:
        a = args.pop(0)
        if a == "--seconds":
            seconds = float(args.pop(0))
        elif a == "--send":
            send = args.pop(0)
        elif a:
            port = a

    port = port or find_port()
    if not port:
        print("monitor: no usb serial adapter found. plug it in or pass the port.")
        return 1

    fd = open_port(port)
    print(f"monitor: {port} at 115200 baud, ctrl-c to quit", file=sys.stderr)
    if send:
        os.write(fd, send.encode())

    # pass single key presses through when run from a real terminal
    stdin_fd = sys.stdin.fileno() if sys.stdin.isatty() else None
    saved = termios.tcgetattr(stdin_fd) if stdin_fd is not None else None
    if stdin_fd is not None:
        tty.setcbreak(stdin_fd)

    end = time.time() + seconds if seconds else None
    try:
        while end is None or time.time() < end:
            watch = [fd] + ([stdin_fd] if stdin_fd is not None else [])
            ready, _, _ = select.select(watch, [], [], 0.2)
            if fd in ready:
                data = os.read(fd, 4096)
                sys.stdout.write(data.decode("utf-8", errors="replace"))
                sys.stdout.flush()
            if stdin_fd is not None and stdin_fd in ready:
                key = os.read(stdin_fd, 1)
                # 0x7F (backspace) twice would reboot the board into its bootloader
                if key and key != b"\x7f":
                    os.write(fd, key)
    except KeyboardInterrupt:
        pass
    finally:
        if saved is not None:
            termios.tcsetattr(stdin_fd, termios.TCSANOW, saved)
        os.close(fd)
    print()
    return 0


if __name__ == "__main__":
    sys.exit(main())
