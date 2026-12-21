#!/usr/bin/env bash
# Sets this PC up as the PTP grandmaster for a Livox Mid-360 (see README.md).
#
#   sudo ./install.sh <interface> [hardware|software]   install / update
#   sudo ./install.sh --uninstall                       remove
#
# Without a mode, hardware time stamping is used when `ethtool -T <interface>`
# reports a PTP hardware clock, software time stamping otherwise.
set -euo pipefail

here=$(cd "$(dirname "$0")" && pwd)
conf_dst=/etc/linuxptp/ptp4l_mid360.conf
default_dst=/etc/default/livox-ptp
unit_dir=/etc/systemd/system
units=(livox-ptp4l.service livox-phc2sys.service)

usage() {
  sed -n '2,8p' "$0" | sed 's/^# \{0,1\}//'
  exit 2
}

if [ "$(id -u)" -ne 0 ]; then
  echo "Run as root: sudo $0 $*" >&2
  exit 1
fi

if [ "${1:-}" = "--uninstall" ]; then
  systemctl disable --now "${units[@]}" 2>/dev/null || true
  for u in "${units[@]}"; do rm -f "$unit_dir/$u"; done
  rm -f "$conf_dst" "$default_dst"
  systemctl daemon-reload
  echo "Removed livox-ptp4l / livox-phc2sys and their settings."
  exit 0
fi

if [ $# -lt 1 ] || [ $# -gt 2 ]; then
  usage
fi
iface=$1
mode=${2:-auto}

for cmd in ptp4l phc2sys ethtool; do
  if ! command -v "$cmd" >/dev/null 2>&1; then
    echo "$cmd not found. Install it first: sudo apt install linuxptp ethtool" >&2
    exit 1
  fi
done
if [ ! -e "/sys/class/net/$iface" ]; then
  echo "Network interface '$iface' not found. Available: $(cd /sys/class/net && echo *)" >&2
  exit 1
fi

caps=$(ethtool -T "$iface" 2>/dev/null || true)
has_hw=no
if grep -q 'hardware-transmit' <<<"$caps" && grep -q 'hardware-receive' <<<"$caps" &&
   grep -q 'hardware-raw-clock' <<<"$caps" &&
   grep -Eq '(PTP Hardware Clock|Hardware timestamp provider index): [0-9]+' <<<"$caps"; then
  has_hw=yes
fi

case "$mode" in
  auto)
    if [ "$has_hw" = yes ]; then mode=hardware; else mode=software; fi
    ;;
  hardware)
    if [ "$has_hw" != yes ]; then
      echo "'$iface' has no PTP hardware clock (see: ethtool -T $iface). Use software mode." >&2
      exit 1
    fi
    ;;
  software) ;;
  *) usage ;;
esac

# Ubuntu's own linuxptp units on the same interface would fight with ours
# (phc2sys@ even synchronizes in the opposite direction).
for u in "ptp4l@$iface.service" "phc2sys@$iface.service" ptp4l.service phc2sys.service timemaster.service; do
  if systemctl is-active --quiet "$u" 2>/dev/null; then
    echo "WARNING: $u is running. Stop and disable it: sudo systemctl disable --now $u" >&2
  fi
done

install -D -m 0644 "$here/ptp4l_mid360.conf" "$conf_dst"
sed -e "s/@IFACE@/$iface/" -e "s/@MODE@/$mode/" "$here/livox-ptp" > "$default_dst"
chmod 0644 "$default_dst"
for u in "${units[@]}"; do install -m 0644 "$here/$u" "$unit_dir/$u"; done
systemctl daemon-reload

systemctl enable livox-ptp4l.service
systemctl restart livox-ptp4l.service
if [ "$mode" = hardware ]; then
  systemctl enable livox-phc2sys.service
  systemctl restart livox-phc2sys.service
else
  systemctl disable --now livox-phc2sys.service 2>/dev/null || true
fi

echo
echo "Installed: PTP grandmaster on $iface ($mode time stamping)."
echo "  settings: $default_dst, $conf_dst"
echo

if command -v timedatectl >/dev/null 2>&1 &&
   timedatectl show -p NTP --value 2>/dev/null | grep -qx yes; then
  echo "NOTE: automatic time sync (NTP) is on. If the PC clock is stepped while the"
  echo "      lidar is running, the lidar time stops matching ROS time for a while."
  echo "      On the robot PC turn it off: sudo timedatectl set-ntp false"
  echo
fi
if command -v ufw >/dev/null 2>&1 && ufw status 2>/dev/null | grep -q '^Status: active'; then
  echo "NOTE: ufw is active. Allow PTP on $iface:"
  echo "      sudo ufw allow in on $iface proto udp to any port 319:320"
  echo
fi

echo "Check:"
echo "  journalctl -u livox-ptp4l -b | grep 'grand master'   # 'assuming the grand master role'"
if [ "$mode" = hardware ]; then
  echo "  journalctl -u livox-phc2sys -f                         # rms / max offset in ns"
fi
echo "  then start the driver: 'time sync detected (time_type 1, PTP/gPTP)' and /diagnostics OK"
