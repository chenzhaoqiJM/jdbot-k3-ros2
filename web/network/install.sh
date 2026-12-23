#!/bin/bash
# Run on the robot as the Web user. Stages the AP but never activates it.
set -euo pipefail
cd "$(dirname "$0")"
user=$(id -un)
test "$user" != root
/usr/bin/python3 -I -c 'import dbus, nacl.public'
command -v dnsmasq >/dev/null || test -x /usr/sbin/dnsmasq
sudo install -D -o root -g root -m 0755 manager.py /usr/local/libexec/jdbot-network
sudo /usr/bin/python3 -I /usr/local/libexec/jdbot-network setup
sudo install -m 0644 jdbot-network{,-boot}@.service /etc/systemd/system/
sudo systemctl daemon-reload
if [[ ${1:-} != --no-enable ]]; then
  sudo systemctl enable "jdbot-network-boot@$user.service" "jdbot-network@$user.service"
fi
sudo systemctl restart "jdbot-network@$user.service"
