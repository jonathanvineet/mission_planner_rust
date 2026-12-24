#!/bin/sh
# Install the ArduPilot udev rule and add the current user to 'dialout'
# (for AppImage / tarball users; the .deb does the udev part itself).
set -e
DIR="$(cd "$(dirname "$0")" && pwd)"
RULES="$DIR/99-ardupilot.rules"
[ -f "$RULES" ] || RULES="$DIR/share/doc/missionplanner-rs/99-ardupilot.rules"
sudo install -m644 "$RULES" /etc/udev/rules.d/99-ardupilot.rules
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=tty
if ! id -nG "$USER" | grep -qw dialout; then
    sudo usermod -aG dialout "$USER"
    echo "Added $USER to 'dialout'. Log out and back in for it to take effect."
fi
echo "Done. Unplug and replug the flight controller."
