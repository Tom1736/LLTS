#!/bin/sh
# Turns WLAN power saving off on a Pi, now and after every boot and reconnect.
# With power saving on, the WLAN chip sleeps between packets: more latency and lower throughput
# for the live view (tools/calib/live.py) and the UDP links between the Pis.
# NetworkManager switches power saving on again each time it connects, so a plain boot script
# would be undone; this installs a NetworkManager dispatcher script, which runs after each
# "up" (boot included) and switches it off again.
# Idempotent: safe to run again.
# usage:  scp tools/setup/wlan_powersave_off.sh tom@<pi>:/tmp/ && ssh tom@<pi> sudo sh /tmp/wlan_powersave_off.sh
# check:  ssh tom@<pi> /sbin/iw dev wlan0 get power_save      (Power save: off)
set -e
[ "$(id -u)" = 0 ] || { echo "run with sudo" >&2; exit 1; }

F=/etc/NetworkManager/dispatcher.d/90-wlan-powersave-off
cat > "$F.tmp" <<'EOF'
#!/bin/sh
# installed by tools/setup/wlan_powersave_off.sh (LLTS): WLAN power saving off after each connect
[ "$2" = up ] || exit 0
case "$1" in
    wlan*) /sbin/iw dev "$1" set power_save off ;;
esac
EOF
chown root:root "$F.tmp"
chmod 755 "$F.tmp"   # NetworkManager only runs root-owned scripts that others cannot write
mv "$F.tmp" "$F"
echo "installed: $F"

for D in /sys/class/net/wlan*; do
    [ -e "$D" ] || continue
    I=${D##*/}
    /sbin/iw dev "$I" set power_save off
    echo "$I: $(/sbin/iw dev "$I" get power_save)"
done
