"""Move the galvo to DAC (vx, vy) volts in the 0-10 V range with a slew limit.
Ramps from the last position in galvo_state (on disk, reset to 0 V after a reboot)."""
import sys, time, gp8403, galvo_state
SLEW = 10.0          # V/s on the DAC side
vx, vy = float(sys.argv[1]), float(sys.argv[2])
assert 0.0 <= vx <= 10.0 and 0.0 <= vy <= 10.0
x0, y0 = galvo_state.read()
d = gp8403.GP8403(range_volts=10)
n = max(1, int(max(abs(vx - x0), abs(vy - y0)) / SLEW / 0.002))
for i in range(1, n + 1):
    d.set_xy(x0 + (vx - x0) * i / n, y0 + (vy - y0) * i / n)
    d.refresh_range()
    time.sleep(0.002)
d.set_xy(vx, vy)
d.close()
galvo_state.write(vx, vy)
time.sleep(0.05)     # settle
print(f"galvo DAC {vx:.2f} {vy:.2f}")
