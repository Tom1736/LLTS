#!/usr/bin/env python3
"""Switch the laser from the keyboard: GPIO 26 (header pin 37) on the Pi 4B, high = laser on.

The pin drives the base of the laser's switching transistor through 2 kOhm
(docs/hardware-setup.md). Uses gp8403.Marker (direct /dev/gpiomem writes, no sudo).
Starts with the laser off. On exit (q, Ctrl+C, SIGTERM) the pin goes low and back to
an input, so the laser is off.

keys:   space / Enter   laser on <-> off (stops blinking)
        b               blink at --hz on <-> off
        q / Esc         quit

usage:  ssh -t tom@192.168.1.88 "cd /tmp && python3 laser_blink.py [--pin 26] [--hz 1]"
        (-t is needed: the keys are read from the terminal)
"""
import argparse
import os
import select
import signal
import sys
import termios
import time
import tty

import gp8403


def main():
    p = argparse.ArgumentParser(description="Switch the laser on a GPIO from the keyboard.")
    p.add_argument("--pin", type=int, default=26, help="BCM GPIO number (default 26)")
    p.add_argument("--hz", type=float, default=1.0, help="blink rate, 50%% duty (default 1)")
    p.add_argument("--blink", action="store_true", help="start blinking instead of off")
    p.add_argument("--dry-run", action="store_true", help="no GPIO, only print the state")
    a = p.parse_args()
    if not sys.stdin.isatty():
        p.error("needs a terminal for the keys (use ssh -t)")

    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))   # run the finally on kill
    laser = gp8403.NoMarker() if a.dry_run else gp8403.Marker(a.pin)
    half = 0.5 / a.hz
    fd = sys.stdin.fileno()
    old_tty = termios.tcgetattr(fd)

    on = False                  # current pin level
    blink = a.blink
    next_edge = time.monotonic()

    def show():
        mode = f"BLINK {a.hz:g} Hz" if blink else "steady"
        state = "ON " if on else "off"
        sys.stdout.write(f"\r\x1b[K  laser {state}  ({mode})   space: on/off  b: blink  q: quit")
        sys.stdout.flush()

    try:
        tty.setcbreak(fd)       # keys arrive one by one, no Enter needed, Ctrl+C still works
        laser.set(on)
        show()
        while True:
            now = time.monotonic()
            if blink and now >= next_edge:
                on = not on
                laser.set(on)
                next_edge += half
                if next_edge < now:                         # fell behind: no burst of edges
                    next_edge = now + half
                show()
            timeout = max(0.0, next_edge - time.monotonic()) if blink else None
            if not select.select([fd], [], [], timeout)[0]:
                continue
            key = os.read(fd, 1)
            if key in (b" ", b"\n", b"\r"):
                blink = False
                on = not on
                laser.set(on)
            elif key in (b"b", b"B"):
                blink = not blink
                if blink:                                   # start with an on phase now
                    on = True
                    laser.set(on)
                    next_edge = time.monotonic() + half
                else:                                       # leave blink mode with laser off
                    on = False
                    laser.set(on)
            elif key in (b"q", b"Q", b"\x1b"):
                break
            show()
    except KeyboardInterrupt:
        pass
    finally:
        laser.close()                                       # low = laser off
        termios.tcsetattr(fd, termios.TCSADRAIN, old_tty)
        print(f"\nstopped, GPIO {a.pin} low (laser off)")


if __name__ == "__main__":
    main()
