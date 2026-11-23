#!/usr/bin/env bash
# Installs (does NOT enable) the NOVA systemd units. Run with sudo.
set -euo pipefail
if [ "$EUID" -ne 0 ]; then echo "run with sudo"; exit 1; fi
HERE="$(cd "$(dirname "$0")" && pwd)"
WS="$(cd "$HERE/../../.." && pwd)"
USER_NAME="${SUDO_USER:-$USER}"
for f in nova-can.service nova-control.service; do
  sed -e "s|__USER__|$USER_NAME|g" -e "s|__WS__|$WS|g" "$HERE/$f" > "/etc/systemd/system/$f"
  echo "installed /etc/systemd/system/$f"
done
systemctl daemon-reload
cat <<MSG

Installed, NOT enabled. Only ONE program may talk to the motors. Disable the others first:
    sudo systemctl disable --now gr0x-motor.service gr0x-can.service my-robot.service my-robot-can.service
Then, once everything works by hand:
    sudo systemctl enable --now nova-can.service nova-control.service
    journalctl -u nova-control.service -f
MSG
