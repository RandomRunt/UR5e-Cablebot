# Cable connection check

Shows in a browser whether an Ethernet cable between a Raspberry Pi and a computer is
connected. It is separate from the ROS workspace: nothing here is built by colcon or used
by the mission.

```
Raspberry Pi (192.168.69.1)  ── Ethernet cable ──  any computer (address given by the Pi)
  dnsmasq: gives the computer an address             Chrome: index.html reads
  ping_server.py: serves /ping.txt                   http://192.168.69.1:8000/ping.txt every second
```

The page says CONNECTED while replies arrive and NOT CONNECTED after 3 s without one.

## Files

| File | Runs on | Purpose |
| --- | --- | --- |
| `index.html` | the computer (Chrome) | The check page. One file, no internet needed. |
| `pi/ping_server.py` | the Pi | Serves `/ping.txt` (new sequence number and time on each request) and the page itself. Standard library only. |
| `pi/dnsmasq-cable-connect-check.conf` | the Pi | DHCP on the wired port: 192.168.69.10-100, no gateway, no DNS. |
| `pi/setup_pi.sh` | the Pi, once | Fixed address on the wired port, installs dnsmasq, starts the server at boot. |

## Set up the Pi (once)

Copy this folder to the Pi, then, **not over an SSH session that uses the wired port**:

```bash
cd cable_connect_check/pi
sudo ./setup_pi.sh                 # or: sudo IFACE=end0 ./setup_pi.sh
```

The wired port then always has 192.168.69.1 and is no longer a normal network port.
The script handles Ubuntu Server (netplan), Ubuntu Desktop / Raspberry Pi OS Bookworm
(NetworkManager) and older Raspberry Pi OS (dhcpcd).

To undo: `sudo rm /etc/netplan/99-cable-connect-check.yaml && sudo netplan apply`
(NetworkManager: `sudo nmcli connection delete cable-connect-check`; dhcpcd: remove the
`# cable-connect-check` block from `/etc/dhcpcd.conf`),
`sudo rm /etc/dnsmasq.d/cable-connect-check.conf`,
`sudo systemctl disable --now cable-connect-check`.

## Use

1. Plug the cable into the computer. Its Ethernet port must be set to automatic (DHCP),
   which is the default. A port with a fixed address gets nothing from the Pi.
2. Open either
   - `index.html` from this folder in Chrome (double-click), or
   - `http://192.168.69.1:8000/` (the Pi serves the same page; nothing to copy).
3. Wait a few seconds for the computer to be given its address.

## If it stays NOT CONNECTED

- On the computer: does the Ethernet port have a 192.168.69.x address? If not, DHCP did not
  work: on the Pi run `systemctl status dnsmasq` and `ip addr show eth0`.
- Does `http://192.168.69.1:8000/ping.txt` open in a browser tab? If it does but the local
  file page still fails, Chrome is blocking the local file from reaching the network; use
  `http://192.168.69.1:8000/` instead.
- On the Pi: `systemctl status cable-connect-check`.
- The computer is also on a network that uses 192.168.69.x (some home routers): change
  the three addresses in the dnsmasq file and `setup_pi.sh` to another range.

## Limits

- "Connected" means the link is up, the computer has an address and HTTP works. It takes a
  few seconds after plugging in, and up to 3 s to notice a pulled cable.
- No encryption or login: use it only on the direct cable.
