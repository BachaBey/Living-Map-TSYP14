#!/usr/bin/env bash
# Save a Wi-Fi network on the Raspberry Pi so it connects to it automatically.
# NetworkManager joins the highest-priority saved network that is in range, at boot and whenever the
# connection drops. Networks can be saved anywhere: the Pi does not need to be in range of them.
#
# Run on the Pi:  sudo bash ~/living_map/RaspberryPi/wifi/add_wifi.sh
# Passwords are typed hidden and stored only in /etc/NetworkManager/system-connections (root only).
set -euo pipefail

if [ "$(id -u)" -ne 0 ]; then
  echo "Run with sudo: sudo bash $0"
  exit 1
fi

echo "Saved Wi-Fi networks (name, priority: higher wins when several are in range):"
nmcli -t -f NAME,TYPE,AUTOCONNECT-PRIORITY connection show | awk -F: '$2 ~ /wireless/ {printf "  %-24s %s\n", $1, $3}'
echo

read -rp "Profile name (e.g. home, university, hotspot): " name
read -rp "Wi-Fi network name (SSID, exactly as shown on a phone): " ssid
echo "Security: 1) password (home, phone hotspot)   2) username + password (eduroam / university)   3) open, no password"
read -rp "Choice [1]: " kind
read -rp "Priority, higher is preferred (e.g. home 30, university 20, hotspot 10): " priority
read -rp "Is the network hidden (not shown in Wi-Fi lists)? [y/N]: " hidden

nmcli connection delete "$name" >/dev/null 2>&1 || true
args=(type wifi con-name "$name" ifname wlan0 ssid "$ssid"
      connection.autoconnect yes connection.autoconnect-priority "${priority:-10}")
[[ "$hidden" =~ ^[yY] ]] && args+=(wifi.hidden yes)

if [ "${kind:-1}" = "3" ]; then
  echo "Open network: if it shows a login web page after connecting, the Pi cannot pass it alone."
elif [ "${kind:-1}" = "2" ]; then
  read -rp "University username / identity (e.g. name@university.tn): " identity
  read -rsp "Password: " password; echo
  # PEAP + MSCHAPv2 is what eduroam and most university networks use
  args+=(wifi-sec.key-mgmt wpa-eap 802-1x.eap peap 802-1x.phase2-auth mschapv2
         802-1x.identity "$identity" 802-1x.password "$password")
else
  read -rsp "Wi-Fi password: " password; echo
  args+=(wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$password")
fi

nmcli connection add "${args[@]}" >/dev/null
echo "Saved '$name' (SSID '$ssid', priority ${priority:-10})."

# The robot's IP changes from one network to another: advertise it as tsyp.local (mDNS)
if ! systemctl is-active --quiet avahi-daemon; then
  apt-get install -y -qq avahi-daemon >/dev/null && systemctl enable --now avahi-daemon
fi
echo "The Pi answers as $(hostname).local on networks that allow it."
