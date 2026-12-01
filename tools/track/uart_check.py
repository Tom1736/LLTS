#!/usr/bin/env python3
"""Check the UART link between the Pis (GPIO14 TX / GPIO15 RX crossed, /dev/ttyAMA0 = PL011).

  uart_check.py echo  [--baud B]              on one Pi: send back every line that arrives
  uart_check.py ping  [--baud B] [--n N]      on the other: send N lines of frame-line size
                                              (~200 bytes) and time their echo
  uart_check.py recv  [--baud B] [--s S]      count lines and checksum errors for S seconds
                                              (e.g. while aimcam -t sends from the other Pi)
Lines carry " *XX" (XOR of the bytes before it), as aimcam -t sends them.
"""
import argparse
import os
import select
import termios
import time
import tty


def open_port(path, baud):
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    tty.setraw(fd)
    a = termios.tcgetattr(fd)
    sp = getattr(termios, f"B{baud}")
    a[2] = (a[2] | termios.CLOCAL | termios.CREAD) & ~termios.CRTSCTS
    a[4] = a[5] = sp
    termios.tcsetattr(fd, termios.TCSANOW, a)
    termios.tcflush(fd, termios.TCIOFLUSH)
    return fd


def checksum(b):
    x = 0
    for c in b:
        x ^= c
    return x


def lines(fd, buf, timeout):
    """Read what arrives within timeout s; returns (complete lines, rest)."""
    r, _, _ = select.select([fd], [], [], timeout)
    if r:
        buf += os.read(fd, 4096)
    *ls, buf = buf.split(b"\n")
    return ls, buf


def ok(line):
    body, sep, ck = line.rpartition(b" *")
    return bool(sep) and len(ck) == 2 and ck == b"%02x" % checksum(body), body


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("mode", choices=("echo", "ping", "recv"))
    ap.add_argument("--port", default="/dev/ttyAMA0")
    ap.add_argument("--baud", type=int, default=3000000)
    ap.add_argument("--n", type=int, default=500)
    ap.add_argument("--s", type=float, default=10)
    a = ap.parse_args()
    fd = open_port(a.port, a.baud)
    buf = b""
    if a.mode == "echo":
        t_end = time.monotonic() + a.s
        n = 0
        while time.monotonic() < t_end:
            ls, buf = lines(fd, buf, 0.2)
            for line in ls:
                os.write(fd, line + b"\n")
                n += 1
        print(f"echoed {n} lines")
    elif a.mode == "recv":
        t_end = time.monotonic() + a.s
        good = bad = 0
        while time.monotonic() < t_end:
            ls, buf = lines(fd, buf, 0.2)
            for line in ls:
                good, bad = (good + 1, bad) if ok(line)[0] else (good, bad + 1)
        print(f"{good} good lines, {bad} damaged in {a.s:g} s at {a.baud} baud")
    else:
        pad = b"x" * 180                                  # a frame line with 5 blobs is ~200 bytes
        rtt, lost, bad = [], 0, 0
        for i in range(a.n):
            body = b"%d %d " % (i, time.monotonic_ns()) + pad
            t0 = time.perf_counter()
            os.write(fd, body + b" *%02x\n" % checksum(body))
            got = False
            t_end = t0 + 0.1
            while not got and time.perf_counter() < t_end:
                ls, buf = lines(fd, buf, 0.02)
                for line in ls:
                    good, b = ok(line)
                    if not good:
                        bad += 1
                    elif b.split()[0] == b"%d" % i:
                        rtt.append(time.perf_counter() - t0)
                        got = True
            lost += not got
            time.sleep(0.002)
        rtt.sort()
        q = lambda f: rtt[int(f * (len(rtt) - 1))] * 1e3 if rtt else float("nan")   # noqa: E731
        print(f"{a.baud} baud: {len(rtt)}/{a.n} echoed, {lost} lost, {bad} damaged; round trip of a "
              f"{len(body) + 5}-byte line: p50 {q(.5):.2f} ms, p90 {q(.9):.2f}, p99 {q(.99):.2f}, max {q(1):.2f} ms")


if __name__ == "__main__":
    main()
