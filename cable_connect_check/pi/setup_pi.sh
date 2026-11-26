#!/usr/bin/env bash
# Cable connection check: one-time setup on the Raspberry Pi.
#
#   sudo ./setup_pi.sh            # wired port eth0
#   sudo IFACE=end0 ./setup_pi.sh # another interface name
#
# It gives the wired port the fixed address 192.168.69.1, installs dnsmasq as
# the DHCP server for that port, and starts ping_server.py at boot.
#
# WARNING: the wired port stops being a normal network port. Do not run this
# over an SSH session that goes through that port; use Wi-Fi or a screen.
set -euo pipefail

IFACE="${IFACE:-eth0}"
PI_IP="192.168.69.1"
PORT="${PORT:-8000}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RUN_USER="${SUDO_USER:-root}"

if [[ $EUID -ne 0 ]]; then
  echo "Run with sudo." >&2
  exit 1
fi
if [[ ! -d "/sys/class/net/$IFACE" ]]; then
  echo "No interface '$IFACE'. Interfaces here: $(ls /sys/class/net | tr '\n' ' ')" >&2
  echo "Run again with IFACE=<name>." >&2
  exit 1
fi

# The dnsmasq file goes in BEFORE the package is installed: on Ubuntu a freshly
# installed dnsmasq with no configuration tries to take DNS port 53 from
# systemd-resolved, fails to start and makes the installation fail.
echo "== dnsmasq configuration"
mkdir -p /etc/dnsmasq.d
sed "s/^interface=.*/interface=$IFACE/" "$HERE/dnsmasq-cable-connect-check.conf" \
  > /etc/dnsmasq.d/cable-connect-check.conf

echo "== Installing dnsmasq"
apt-get update
apt-get install -y dnsmasq

echo "== Fixed address $PI_IP on $IFACE"
if command -v nmcli >/dev/null && systemctl is-active --quiet NetworkManager; then
  # Ubuntu Desktop, Raspberry Pi OS Bookworm and later.
  nmcli connection delete cable-connect-check >/dev/null 2>&1 || true
  nmcli connection add type ethernet ifname "$IFACE" con-name cable-connect-check \
    ipv4.method manual ipv4.addresses "$PI_IP/24" ipv4.never-default yes \
    ipv6.method link-local connection.autoconnect yes connection.autoconnect-priority 100
  # Fails harmlessly when no cable is plugged in; it comes up with the link.
  nmcli connection up cable-connect-check >/dev/null 2>&1 || true
elif command -v netplan >/dev/null; then
  # Ubuntu Server (netplan + systemd-networkd). 99- is read last, so it
  # overrides the image's own "dhcp4: true" for this port.
  cat > /etc/netplan/99-cable-connect-check.yaml <<EOF
network:
  version: 2
  ethernets:
    $IFACE:
      dhcp4: false
      dhcp6: false
      optional: true
      ignore-carrier: true
      addresses: [$PI_IP/24]
EOF
  chmod 600 /etc/netplan/99-cable-connect-check.yaml
  netplan generate
  netplan apply
elif [[ -f /etc/dhcpcd.conf ]]; then
  # Raspberry Pi OS Bullseye and earlier.
  if ! grep -q "# cable-connect-check" /etc/dhcpcd.conf; then
    cat >> /etc/dhcpcd.conf <<EOF

# cable-connect-check
interface $IFACE
static ip_address=$PI_IP/24
nogateway
EOF
  fi
  systemctl restart dhcpcd
else
  echo "No NetworkManager, netplan or dhcpcd found: set $PI_IP/24 on $IFACE by hand." >&2
  exit 1
fi

systemctl enable dnsmasq
systemctl restart dnsmasq

if command -v ufw >/dev/null && ufw status | grep -q "Status: active"; then
  echo "== Firewall (ufw is active): allow DHCP and the ping server on $IFACE"
  ufw allow in on "$IFACE" to any port 67 proto udp
  ufw allow in on "$IFACE" to any port "$PORT" proto tcp
fi

echo "== Ping server service"
cat > /etc/systemd/system/cable-connect-check.service <<EOF
[Unit]
Description=Cable connection check ping server
After=network.target

[Service]
User=$RUN_USER
ExecStart=/usr/bin/python3 $HERE/ping_server.py --port $PORT
Restart=always
RestartSec=2

[Install]
WantedBy=multi-user.target
EOF
systemctl daemon-reload
systemctl enable --now cable-connect-check.service
systemctl restart cable-connect-check.service

echo
echo "Done. Plug the cable into a computer, wait a few seconds, then open"
echo "  http://$PI_IP:$PORT/        (or the local index.html file) in Chrome."
echo "Check:  systemctl status dnsmasq cable-connect-check"
