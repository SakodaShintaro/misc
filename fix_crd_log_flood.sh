#!/bin/bash
# Stop Chrome Remote Desktop from flooding the journal/syslog with WebRTC SRTP errors
# ("Failed to unprotect SRTCP/RTCP packet"), which once grew /var/log/syslog.1 to 36 GB.
# Requires systemd >= 253 (LogFilterPatterns). Takes effect on the next restart of the CRD service.
set -eux

DROPIN_DIR=/etc/systemd/system/chrome-remote-desktop@.service.d
sudo mkdir -p "$DROPIN_DIR"
sudo tee "$DROPIN_DIR/log-filter.conf" > /dev/null << 'EOF'
[Service]
# Drop the noisy WebRTC SRTP messages before they reach journald (and therefore rsyslog).
LogFilterPatterns=~srtp_(session|transport)\.cc
EOF
sudo systemctl daemon-reload
systemctl cat chrome-remote-desktop@.service | tail -4
