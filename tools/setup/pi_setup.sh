#!/bin/sh
# Base setup of a freshly flashed Pi (made after the Pi 4B reinstall of 2026-12-05).
# Copies what the Pi 3B already has:
#   - passwordless sudo for tom          (/etc/sudoers.d/010-tom-nopasswd)
#   - header I2C at 400 kHz              (GPIO2/3, /dev/i2c-1, for the GP8403 DAC at 0x5F)
#   - camera I2C at 400 kHz              (ROI writes)
#   - OV9281 camera overlay              (camera_auto_detect does not find the OV9281)
#   - PL011 UART on GPIO14/15            (enable_uart=1, disable-bt, no serial console)
#   - i2c-dev at boot, i2c-tools
# Idempotent: safe to run again. Backs up config.txt and cmdline.txt once per day.
# usage (from the Mac):  scp tools/setup/pi_setup.sh pi4:/tmp/ && ssh -t pi4 sudo sh /tmp/pi_setup.sh
#        then reboot:    ssh pi4 sudo reboot
# WLAN power saving off (live view, UDP links): run tools/setup/wlan_powersave_off.sh the same way.
set -e
[ "$(id -u)" = 0 ] || { echo "run with sudo" >&2; exit 1; }

USER_NAME=${SUDO_USER:-tom}
CFG=/boot/firmware/config.txt
CMD=/boot/firmware/cmdline.txt
DAY=$(date +%F)

# 1. passwordless sudo
F=/etc/sudoers.d/010-$USER_NAME-nopasswd
echo "$USER_NAME ALL=(ALL) NOPASSWD: ALL" > "$F.tmp"
chmod 440 "$F.tmp"
visudo -cf "$F.tmp" >/dev/null && mv "$F.tmp" "$F"
echo "sudo:    $F"

# 2. config.txt
[ -e "$CFG.bak-$DAY" ] || cp "$CFG" "$CFG.bak-$DAY"
sed -i 's/^camera_auto_detect=1/camera_auto_detect=0/' "$CFG"
sed -i 's/^#\s*dtparam=i2c_arm=on/dtparam=i2c_arm=on/' "$CFG"
grep -q '^dtparam=i2c_arm=on' "$CFG" || echo 'dtparam=i2c_arm=on' >> "$CFG"
# the file ends in [all]; everything appended below applies to every model
for L in dtparam=i2c_arm_baudrate=400000 dtparam=i2c_vc_baudrate=400000 \
         dtoverlay=ov9281 enable_uart=1 dtoverlay=disable-bt core_freq_min=500; do
    grep -qx "$L" "$CFG" || echo "$L" >> "$CFG"
done
echo "config:  $CFG (backup $CFG.bak-$DAY)"

# 3. no login console on the UART
[ -e "$CMD.bak-$DAY" ] || cp "$CMD" "$CMD.bak-$DAY"
sed -i 's/console=serial0,[0-9]* *//' "$CMD"
# full clocks always: ondemand drops the core clock to 250 MHz after a few seconds of
# I2C-bound work, which halves the I2C bus (DAC) speed (core_freq_min above pins the core)
grep -q 'cpufreq.default_governor=' "$CMD" || sed -i '1 s/$/ cpufreq.default_governor=performance/' "$CMD"
# Raspberry Pi OS sets ondemand again from a udev rule at boot; a rule of the same
# name in /etc overrides it (the cmdline setting alone is not enough)
printf '%s\n' '# LLTS: overrides /usr/lib/udev/rules.d/60-ondemand-governor.rules' \
    'KERNEL=="cpu*", SUBSYSTEM=="cpu", ATTR{cpufreq/scaling_governor}="performance"' \
    > /etc/udev/rules.d/60-ondemand-governor.rules
systemctl disable --now serial-getty@ttyAMA0.service 2>/dev/null || true
systemctl disable --now serial-getty@ttyS0.service 2>/dev/null || true
systemctl disable --now hciuart.service 2>/dev/null || true
echo "cmdline: $(cat "$CMD")"

# 4. i2c-dev and tools
grep -qx i2c-dev /etc/modules || echo i2c-dev >> /etc/modules
apt-get install -y -qq i2c-tools >/dev/null && echo "i2c-tools installed"

echo "done; reboot to apply: sudo reboot"
