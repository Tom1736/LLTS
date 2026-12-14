#!/usr/bin/env python3
"""Set the DAC to a constant voltage (0-10 V range) and leave it there.

    python3 dac_set.py 3.3          # channel 0
    python3 dac_set.py 3.3 1        # channel 1
    python3 dac_set.py 3.3 both
"""
import sys

import gp8403

v = float(sys.argv[1])
ch = sys.argv[2] if len(sys.argv) > 2 else "0"
dac = gp8403.GP8403(range_volts=10)
code = dac.set_volts(v, [0, 1] if ch == "both" else [int(ch)], combined=False)
dac.close()
print(f"channel {ch}: {gp8403.code_to_volts(code, 10):.3f} V (code {code})")
