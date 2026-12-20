#!/bin/bash

set -euo pipefail

SERVICE_FILE="/etc/systemd/system/reload-udev.service"

if [[ "$EUID" -ne 0 ]]; then
  echo "This script must be run as root or with sudo."
  exit 1
fi

cat > "$SERVICE_FILE" <<'EOF'
[Unit]
Description=Reload Udev Rules and Trigger Events
After=network.target

[Service]
Type=oneshot
ExecStart=/bin/sh -c "udevadm control --reload-rules && udevadm trigger"
RemainAfterExit=yes

[Install]
WantedBy=multi-user.target
EOF

chmod 644 "$SERVICE_FILE"

systemctl daemon-reload
systemctl enable reload-udev.service
systemctl start reload-udev.service
systemctl status reload-udev.service --no-pager
