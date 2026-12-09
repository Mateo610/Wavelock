#!/usr/bin/env bash
# Ground radio for the real drone on Pablo: RTL8812AU (from the WiFiLink box) + wfb-ng.
#   bash ground/radio/setup_pablo_radio.sh            # plug the RTL8812AU in first
#   GS_KEY=/media/$USER/SDCARD/gs.key bash ground/radio/setup_pablo_radio.sh   # also install the drone's key
# Safe to re-run. After it: video RTP/H.265 on UDP 5600, MAVLink on UDP 14550 (both to 127.0.0.1).
#
# Verified off-Pablo: the patched driver (svpcom/rtl8812au v5.2.20) compiles against 7.0.0-42-generic.
# Kernel 7.0 also ships its own rtw88_8812au driver, which would grab the adapter first: we block it.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
CHANNEL="${WFB_CHANNEL:-161}"          # must match the drone (RunCam's PixelPilot guide uses 161)
SRC="${WFB_SRC:-$HOME/.cache/wavelock}"
say() { printf '\n\033[1;36m==> %s\033[0m\n' "$*"; }
need_reboot=0

say "1/6 Packages"
sudo apt-get update -qq
sudo apt-get install -y dkms git build-essential bc "linux-headers-$(uname -r)" ethtool iw usbutils \
  gstreamer1.0-tools gstreamer1.0-plugins-good gstreamer1.0-plugins-bad gstreamer1.0-libav

say "2/6 Block the kernel's own 8812AU driver (rtw88) so the wfb-patched one gets the adapter"
BL=/etc/modprobe.d/wavelock-wfb.conf
if [ ! -f "$BL" ]; then
  printf 'blacklist rtw88_8812au\nblacklist rtw88_8821au\nblacklist 8812au\nblacklist rtl8812au\n' | sudo tee "$BL" >/dev/null
  need_reboot=1
fi
sudo modprobe -r rtw88_8812au 2>/dev/null || true

say "3/6 Patched RTL8812AU driver (svpcom, DKMS: rebuilds itself on kernel updates)"
if dkms status 2>/dev/null | grep -q "rtl8812au.*installed"; then
  echo "already installed: $(dkms status | grep rtl8812au)"
else
  mkdir -p "$SRC"
  [ -d "$SRC/rtl8812au" ] || git clone -b v5.2.20 https://github.com/svpcom/rtl8812au.git "$SRC/rtl8812au"
  git -C "$SRC/rtl8812au" pull -q --ff-only || true
  # stale DKMS sources from a failed attempt break the install (wfb-ng issue #341)
  for v in $(dkms status 2>/dev/null | grep rtl8812au | sed -E 's#rtl8812au/([^,: ]+).*#\1#' | sort -u); do
    sudo dkms remove "rtl8812au/$v" --all || true
  done
  (cd "$SRC/rtl8812au" && sudo ./dkms-install.sh)
fi
sudo modprobe 88XXau_wfb || true

say "4/6 Find the adapter"
WLAN=""
for i in /sys/class/net/*; do
  n="$(basename "$i")"
  if [ "$(ethtool -i "$n" 2>/dev/null | awk '/^driver:/{print $2}')" = "rtl88xxau_wfb" ]; then WLAN="$n"; fi
done
if [ -z "$WLAN" ]; then
  lsusb | grep -iE "0bda:8812|0bda:881a|2357:0101|0846:9052|realtek" || echo "(no Realtek USB adapter seen by lsusb)"
  if [ "$need_reboot" = 1 ]; then
    echo "Reboot once (driver blocklist changed), then re-run this script."
  else
    echo "No interface uses rtl88xxau_wfb. Is the RTL8812AU plugged in? 'dmesg | tail -30' shows why."
  fi
  exit 1
fi
echo "adapter: $WLAN"
# keep NetworkManager's hands off it (wfb-ng puts it in monitor mode)
NM=/etc/NetworkManager/conf.d/wavelock-wfb.conf
if [ -d /etc/NetworkManager/conf.d ] && [ ! -f "$NM" ]; then
  printf '[keyfile]\nunmanaged-devices=driver:rtl88xxau_wfb\n' | sudo tee "$NM" >/dev/null
  sudo systemctl reload NetworkManager || true
fi

say "5/6 wfb-ng ground station"
if ! command -v wfb-cli >/dev/null; then
  [ -d "$SRC/wfb-ng" ] || git clone -b stable https://github.com/svpcom/wfb-ng.git "$SRC/wfb-ng"
  (cd "$SRC/wfb-ng" && sudo ./scripts/install_gs.sh "$WLAN")
else
  echo "already installed: $(command -v wfb-cli)"
fi
[ -f /etc/wifibroadcast.cfg ] && [ ! -f /etc/wifibroadcast.cfg.orig ] && sudo cp /etc/wifibroadcast.cfg /etc/wifibroadcast.cfg.orig
sed "s/@CHANNEL@/$CHANNEL/" "$HERE/wifibroadcast.cfg" | sudo tee /etc/wifibroadcast.cfg >/dev/null
echo "wrote /etc/wifibroadcast.cfg (channel $CHANNEL)"

say "6/6 Link key"
if [ -n "${GS_KEY:-}" ]; then
  sudo install -m 600 "$GS_KEY" /etc/gs.key
  echo "installed the drone's gs.key"
else
  echo "Using whatever /etc/gs.key is there. It MUST be the gs.key the WiFiLink wrote to its microSD card"
  echo "on first boot (docs/RADIO.md); otherwise you get no video/telemetry. Re-run with GS_KEY=<path>."
fi
sudo systemctl enable wifibroadcast@gs >/dev/null 2>&1 || true
sudo systemctl restart wifibroadcast@gs

cat <<MSG

Ground radio ready on $WLAN, channel $CHANNEL.
  link health:   wfb-cli gs
  video:         uv run python -m ground.video.view --codec h265
  MAVLink:       uv run python -m ground.gamepad.live --url udpin:0.0.0.0:14550
MSG
