"""Last DAC position of the galvo, kept on disk so every script can ramp from where it really is.

Why not /dev/shm: systemd-logind deletes a user's files there about 10 s after the user's last
session ends (RemoveIPC), which happens between short SSH calls. A script that then assumes
0 V makes the galvo jump from wherever it is to the corner. That happened on 2026-11-30.

The file also stores the boot id. After a reboot the GP8403 is back at its power-up value
(0 V on both channels), so a state from an earlier boot is replaced by (0, 0).
"""
import os

PATH = os.path.expanduser("~/.llts_galvo_state")
POWER_UP = (0.0, 0.0)


def _boot_id():
    try:
        return open("/proc/sys/kernel/random/boot_id").read().strip()
    except OSError:
        return "unknown"


def read():
    try:
        boot, x, y = open(PATH).read().split()
        if boot == _boot_id():
            return float(x), float(y)
    except (OSError, ValueError):
        pass
    return POWER_UP


def write(x, y):
    tmp = PATH + ".tmp"
    with open(tmp, "w") as f:
        f.write(f"{_boot_id()} {x:.4f} {y:.4f}\n")
    os.replace(tmp, PATH)
