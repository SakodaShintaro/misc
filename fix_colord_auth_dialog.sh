#!/bin/bash
# Suppress the polkit dialog "Authentication is required to create/remove a color managed device"
# that appears on remote desktop sessions (e.g. Chrome Remote Desktop).
# polkit >= 0.106 (Ubuntu 24.04 uses 124) reads only JavaScript rules, not .pkla files.
set -eux

sudo tee /etc/polkit-1/rules.d/45-allow-colord.rules > /dev/null << 'EOF'
polkit.addRule(function(action, subject) {
    if ((action.id == "org.freedesktop.color-manager.create-device" ||
         action.id == "org.freedesktop.color-manager.create-profile" ||
         action.id == "org.freedesktop.color-manager.delete-device" ||
         action.id == "org.freedesktop.color-manager.delete-profile" ||
         action.id == "org.freedesktop.color-manager.modify-device" ||
         action.id == "org.freedesktop.color-manager.modify-profile") &&
        subject.isInGroup("sudo")) {
        return polkit.Result.YES;
    }
});
EOF
sudo systemctl restart polkit
