#!/usr/bin/env bash
# One-time setup of the Raspberry Pi 5 for RoboMimic. Owner: M3.
#
# Run on the Pi (Raspberry Pi OS 64-bit, Bookworm or later), from the repo root:
#
#   bash scripts/setup_pi.sh
#
# Safe to run again. It:
#   1. turns on UART0 on GPIO14/15 (header pins 8/10) -> /dev/ttyAMA0 for the ESP32
#   2. removes the Linux login console from the serial port
#   3. installs Docker and adds you to the docker, dialout and video groups
#   4. finds the USB webcam and writes docker/.env for compose
# Reboot when it asks, then run it once more: the second run only checks.
set -euo pipefail

say()  { printf '\n\033[1m== %s\033[0m\n' "$*"; }
ok()   { printf '   \033[32mOK\033[0m   %s\n' "$*"; }
warn() { printf '   \033[33mWARN\033[0m %s\n' "$*"; }

REPO_DIR="$(cd "$(dirname "$0")/.." && pwd)"
NEED_REBOOT=0

say "Board"
MODEL="$(tr -d '\0' < /proc/device-tree/model 2>/dev/null || echo unknown)"
echo "   $MODEL, $(uname -m), kernel $(uname -r), page size $(getconf PAGE_SIZE)"
[[ "$(uname -m)" == aarch64 ]] || { echo "Needs the 64-bit Raspberry Pi OS."; exit 1; }
[[ "$MODEL" == *"Raspberry Pi 5"* ]] || warn "not a Pi 5: the UART steps below assume one"

say "UART0 on GPIO14/15 for the ESP32"
CONFIG=/boot/firmware/config.txt
CMDLINE=/boot/firmware/cmdline.txt
[[ -f "$CONFIG" ]] || { CONFIG=/boot/config.txt; CMDLINE=/boot/cmdline.txt; }
if grep -qE '^\s*dtparam=uart0(=on)?\s*$' "$CONFIG"; then
    ok "dtparam=uart0=on already in $CONFIG"
else
    printf '\n# RoboMimic: UART0 on GPIO14/15 -> /dev/ttyAMA0 (ESP32 micro-ROS link)\ndtparam=uart0=on\n' \
        | sudo tee -a "$CONFIG" > /dev/null
    ok "added dtparam=uart0=on to $CONFIG"
    NEED_REBOOT=1
fi
if grep -qE 'console=(serial0|ttyAMA0)' "$CMDLINE"; then
    sudo cp "$CMDLINE" "$CMDLINE.bak-robomimic"
    sudo sed -i -E 's/ ?console=(serial0|ttyAMA0),[0-9]+//g' "$CMDLINE"
    ok "removed the serial login console from $CMDLINE (backup: $CMDLINE.bak-robomimic)"
    NEED_REBOOT=1
else
    ok "no login console on the serial port"
fi
sudo systemctl disable --now serial-getty@ttyAMA0.service > /dev/null 2>&1 || true

say "Docker"
if command -v docker > /dev/null; then
    ok "$(docker --version)"
else
    curl -fsSL https://get.docker.com | sudo sh
    ok "installed $(docker --version)"
fi
docker compose version > /dev/null 2>&1 && ok "$(docker compose version)" \
    || warn "docker compose plugin missing: sudo apt install docker-compose-plugin"
for g in docker dialout video; do
    if id -nG "$USER" | grep -qw "$g"; then
        ok "$USER is in group $g"
    else
        sudo usermod -aG "$g" "$USER"
        ok "added $USER to group $g"
        NEED_REBOOT=1
    fi
done

say "Tools"
sudo apt-get update -qq && sudo apt-get install -y -qq v4l-utils > /dev/null && ok "v4l-utils"

if [[ $NEED_REBOOT == 1 ]]; then
    say "Reboot needed"
    echo "   Run:  sudo reboot"
    echo "   Then: bash scripts/setup_pi.sh   (second run checks the UART and webcam)"
    exit 0
fi

say "Serial port"
if [[ -e /dev/ttyAMA0 ]]; then
    ok "$(ls -l /dev/ttyAMA0)"
else
    warn "/dev/ttyAMA0 missing: check 'dtparam=uart0=on' in $CONFIG and reboot"
fi

say "Webcam"
# On the Pi 5, /dev/video19+ belong to the ISP and HEVC decoder; the USB camera
# is the first /dev/videoN listed under a 'usb' entry.
CAM="$(v4l2-ctl --list-devices 2>/dev/null \
      | awk '/usb/ {f=1; next} f && /\/dev\/video/ {print $1; exit} /^$/ {f=0}')"
if [[ -n "$CAM" ]]; then
    ok "USB webcam at $CAM"
    echo "CAMERA_DEVICE=$CAM" > "$REPO_DIR/docker/.env"
    ok "wrote docker/.env (CAMERA_DEVICE=$CAM)"
else
    warn "no USB webcam found; plug it into a blue USB 3 port and run this again"
    v4l2-ctl --list-devices 2>/dev/null || true
fi

say "Done"
echo "   Start everything:   docker compose -f docker/compose.yaml up --build"
echo "   (the first build downloads ROS 2 and MediaPipe: 10-20 minutes)"
