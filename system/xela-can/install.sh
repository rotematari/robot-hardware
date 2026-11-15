#!/bin/sh
# One-time setup, run with sudo. After it, plugging in the VScom USB-CAN Plus
# brings can0 up by itself and unplugging it takes can0 down.
#   sudo ./install.sh            install and start now if the adapter is plugged in
#   sudo ./install.sh --remove   remove the rule and the service
set -eu
RULE=/etc/udev/rules.d/90-xela-vscom-can.rules
UNIT=/etc/systemd/system/xela-can@.service
HERE=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)

if [ "$(id -u)" -ne 0 ]; then
    echo "Run with sudo: sudo $0 $*" >&2
    exit 1
fi

if [ "${1:-}" = "--remove" ]; then
    systemctl stop 'xela-can@*.service' 2>/dev/null || true
    rm -f "$RULE" "$UNIT"
    systemctl daemon-reload
    udevadm control --reload-rules
    echo "Removed. can0 is no longer brought up at plug-in."
    exit 0
fi

# Stop our own instances first, so the slcand left below is one started by hand.
systemctl stop 'xela-can@*.service' 2>/dev/null || true
if pgrep -x slcand >/dev/null; then
    echo "Stopping the slcand that was started by hand."
    pkill -x slcand || true
    sleep 1
fi

install -m 0644 "$HERE/90-xela-vscom-can.rules" "$RULE"
install -m 0644 "$HERE/xela-can@.service" "$UNIT"
systemctl daemon-reload
udevadm control --reload-rules
udevadm trigger --action=add --subsystem-match=tty --property-match=ID_MODEL=VScom_USB-CAN_Plus
udevadm settle

# An adapter that is already plugged in does not start the service by a new
# device event, so start its instance directly. Safe to run again at any time.
for link in /dev/serial/by-id/*VScom_USB-CAN_Plus*; do
    [ -e "$link" ] || continue
    systemctl restart "xela-can@$(basename "$(readlink -f "$link")").service" || true
    break
done
sleep 2
if ip -br link show can0 2>/dev/null | grep -q UP; then
    echo "can0 is up. From now on it comes up when the adapter is plugged in."
else
    echo "Installed. can0 is not up now: plug in the adapter, then check with:"
    echo "  ip -br link show can0"
    echo "  systemctl status 'xela-can@*'"
fi
