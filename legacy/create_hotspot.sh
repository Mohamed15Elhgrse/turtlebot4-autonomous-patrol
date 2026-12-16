#!/usr/bin/env bash
# One-time setup on a NEW laptop: create the hotspot the TurtleBot 4 connects to.
# The robot looks for SSID "Galaxy A712CB7" on 5 GHz with WPA2.
# Usage: bash create_hotspot.sh   (asks for the Wi-Fi password)
SSID="Galaxy A712CB7"
WIFI_IF=$(nmcli -t -f DEVICE,TYPE dev | awk -F: '$2=="wifi"{print $1; exit}')
[ -z "$WIFI_IF" ] && { echo "No Wi-Fi device found"; exit 1; }

if nmcli -t -f NAME con show | grep -qx tb4-hotspot; then
  echo "Hotspot 'tb4-hotspot' already exists on this laptop - nothing to do."
  exit 0
fi

read -s -p "Wi-Fi password for '$SSID': " PASS; echo
nmcli radio wifi on
nmcli con add type wifi ifname "$WIFI_IF" con-name tb4-hotspot autoconnect no ssid "$SSID" \
  802-11-wireless.mode ap 802-11-wireless.band a 802-11-wireless.channel 36 \
  ipv4.method shared ipv6.method ignore \
  wifi-sec.key-mgmt wpa-psk wifi-sec.proto rsn wifi-sec.pairwise ccmp wifi-sec.pmf disable \
  wifi-sec.psk "$PASS" \
  && nmcli con up tb4-hotspot \
  && echo "Done. Hotspot is on. Next time just run: bash connect_turtlebot.sh" \
  || echo "Failed - this laptop's Wi-Fi may not support a 5 GHz hotspot. Use the phone hotspot (5 GHz) instead."
