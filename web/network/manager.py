"""NetworkManager bridge for the local JDBot Web process. No shell or Wi-Fi secrets in argv."""
import base64
import json
import os
from pathlib import Path
import pwd
import secrets
import socket
import subprocess
import sys
import time
import uuid

import dbus
from nacl.public import Box, PrivateKey, PublicKey

RUN = Path('/run/jdbot-network')
CONFIG = Path('/etc/jdbot-network.json')
IFACE = 'wlP4p1s0'
SSID = 'JDBot-K3'
ADDRESS = '192.168.66.1'
NM = 'org.freedesktop.NetworkManager'
ROOT = '/org/freedesktop/NetworkManager'
WIFI = '802-11-wireless'


def profile(ssid, password, uid, ap=False):
    data = {
        'connection': {'id': ssid, 'uuid': uid, 'type': WIFI, 'interface-name': IFACE,
                       'autoconnect': False},
        WIFI: {'mode': 'ap' if ap else 'infrastructure', 'ssid': dbus.ByteArray(ssid.encode())},
        WIFI + '-security': {'key-mgmt': 'wpa-psk', 'psk': password,
                             'proto': dbus.Array(['rsn'], signature='s')},
        'ipv4': {'method': 'auto', 'may-fail': False},
        'ipv6': {'method': 'disabled' if ap else 'auto'},
    }
    if ap:
        data[WIFI].update(band='bg', channel=dbus.UInt32(6))
        data['ipv4'] = {'method': 'shared', 'never-default': True, 'address-data': dbus.Array(
            [dbus.Dictionary({'address': ADDRESS, 'prefix': dbus.UInt32(24)}, signature='sv')],
            signature='a{sv}')}
    return dbus.Dictionary(data, signature='sa{sv}')


class Manager:
    def __init__(self):
        self.bus = dbus.SystemBus()
        self.nm = self.interface(ROOT, '')
        self.settings = self.interface(ROOT + '/Settings', '.Settings')

    def interface(self, path, suffix):
        return dbus.Interface(self.bus.get_object(NM, path), NM + suffix)

    def prop(self, path, suffix, key):
        obj = self.bus.get_object(NM, path)
        return dbus.Interface(obj, dbus.PROPERTIES_IFACE).Get(NM + suffix, key, timeout=3)

    def entry(self, path):
        return self.interface(path, '.Settings.Connection')

    def current(self):
        try:
            dev = self.nm.GetDeviceByIpIface(IFACE, timeout=3)
            if self.prop(dev, '.Device', 'State') != 100:
                return None
            ip = self.prop(dev, '.Device', 'Ip4Config')
            addresses = self.prop(ip, '.IP4Config', 'AddressData')
            active = self.prop(dev, '.Device', 'ActiveConnection')
            path = self.prop(active, '.Connection.Active', 'Connection')
            data = self.entry(path).GetSettings(timeout=3)
            for value in addresses:
                address = str(value['address'])
                if not address.startswith('169.254.'):
                    return (str(data['connection']['uuid']), address,
                            bytes(data[WIFI]['ssid']).decode(errors='replace'))
        except (KeyError, dbus.DBusException):
            pass
        return None

    def known(self, ssid):
        matches = []
        for path in self.settings.ListConnections():
            data = self.entry(path).GetSettings()
            w = data.get(WIFI, {})
            conn = data['connection']
            if (w.get('mode', 'infrastructure') == 'infrastructure' and
                    bytes(w.get('ssid', [])) == ssid.encode() and
                    conn.get('interface-name', IFACE) == IFACE):
                matches.append((int(conn.get('timestamp', 0)), str(conn['uuid'])))
        return max(matches)[1] if matches else None

    def activate(self, uid):
        try:
            subprocess.run(['/usr/bin/nmcli', '--wait', '20', 'connection', 'up',
                            'uuid', uid, 'ifname', IFACE], timeout=23, check=False,
                           stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                           stderr=subprocess.DEVNULL)
        except subprocess.TimeoutExpired:
            pass
        active = self.current()
        return bool(active and active[0] == uid)

    def stage(self, data):
        return self.entry(self.settings.AddConnectionUnsaved(data))


def setup(nm):
    support = subprocess.check_output(
        ['/usr/bin/nmcli', '-g', 'WIFI-PROPERTIES.AP', 'device', 'show', IFACE],
        env=dict(os.environ, LC_ALL='C'), text=True)
    if support.strip() != 'yes':
        raise SystemExit(f'{IFACE} does not support AP mode')
    if not CONFIG.exists():
        with CONFIG.open('x') as f:
            json.dump({'uuid': str(uuid.uuid4()), 'psk': secrets.token_hex(10),
                       'admin': secrets.token_urlsafe(15)}, f)
    config = json.loads(CONFIG.read_text())
    uid = config['uuid']
    for path in nm.settings.ListConnections():
        info = nm.entry(path).GetSettings()['connection']
        if info['uuid'] == uid:
            return
        if info['id'] == SSID:
            raise SystemExit(f'Existing profile name conflicts with {SSID}')
    nm.settings.AddConnection(profile(SSID, config['psk'], uid, ap=True))


def boot(nm, ap):
    # Let NM try its existing autoconnect profiles. No Internet probe, no
    # runtime watchdog that would preempt a demo when a saved SSID reappears.
    for _ in range(40):
        if nm.current():
            return
        time.sleep(.5)
    if not nm.current() and not nm.activate(ap):
        time.sleep(2)
        if not nm.current() and not nm.activate(ap):
            raise RuntimeError('hotspot unavailable')


def prepare(nm, ap, request):
    if request.get('action') == 'hotspot':
        return ap, None
    name, password = request.get('ssid'), request.get('password')
    if (request.get('action') != 'join' or not isinstance(name, str) or
            not isinstance(password, str) or not 1 <= len(name.encode()) <= 32 or
            name == SSID or not name.strip() or not name.isprintable()):
        raise ValueError()
    if not password:
        return nm.known(name), None
    if not 8 <= len(password.encode()) <= 63 or not password.isprintable():
        raise ValueError()
    uid = str(uuid.uuid4())
    return uid, profile(name, password, uid)


def change(nm, ap, uid, data):
    previous = nm.current()
    if previous and previous[0] == uid:
        return 'ok'
    staged = None
    try:
        if data:
            staged = nm.stage(data)
        if nm.activate(uid):
            if staged:
                data['connection']['autoconnect'] = True
                data['connection']['autoconnect-priority'] = dbus.Int32(15)
                staged.Update(data)
            return 'ok'
    except dbus.DBusException:
        pass
    if staged:
        try:
            staged.Delete()
        except dbus.DBusException:
            pass
    current = nm.current()
    if previous and ((current and current[0] == previous[0]) or nm.activate(previous[0])):
        return 'restored'
    return 'fallback' if nm.activate(ap) else 'failed'


class Server:
    def __init__(self, nm, config):
        self.nm = nm
        self.ap = config['uuid']
        self.admin = config['admin']
        self.secret = PrivateKey.generate()
        self.challenge = secrets.token_hex(16)
        self.next_attempt = 0

    def publish(self):
        current = self.nm.current()
        status = dict(mode=('hotspot' if current[0] == self.ap else 'wifi') if current else 'offline',
                      ip=current[1] if current else '', ssid=current[2] if current else '',
                      hostname=socket.gethostname() + '.local', hotspot=SSID, address=ADDRESS,
                      publicKey=base64.b64encode(bytes(self.secret.public_key)).decode(),
                      challenge=self.challenge)
        temp = RUN / 'state.tmp'
        temp.write_text(json.dumps(status))
        temp.chmod(0o644)
        temp.replace(RUN / 'state.json')

    def handle(self, client):
        client.settimeout(2)
        packet = client.recv(1024)
        if time.monotonic() < self.next_attempt:
            return 'slow'
        self.next_attempt = time.monotonic() + 1
        try:
            buf = base64.b64decode(packet, validate=True)
            data = json.loads(Box(self.secret, PublicKey(buf[:32])).decrypt(buf[32:]))
            if (data['challenge'] != self.challenge or
                    not secrets.compare_digest(data['admin'], self.admin)):
                return 'auth'
        except Exception:
            return 'auth'
        self.challenge = secrets.token_hex(16)
        self.publish()
        try:
            uid, settings = prepare(self.nm, self.ap, data)
        except ValueError:
            return 'invalid'
        if not uid:
            return 'unknown'
        client.settimeout(5)
        client.sendall(b'ready')
        # No profile or activation until the ROS process confirms fresh,
        # stationary feedback. Timeout, disconnect or restart means abort.
        if client.recv(8) != b'go':
            return 'unsafe'
        return change(self.nm, self.ap, uid, settings)

    def run(self, user):
        path = RUN / 'control.sock'
        path.unlink(missing_ok=True)
        with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as server:
            server.bind(str(path))
            path.chmod(0o600)
            os.chown(path, pwd.getpwnam(user).pw_uid, -1)
            server.listen(2)
            server.settimeout(2)
            self.publish()
            while True:
                try:
                    client, _ = server.accept()
                except socket.timeout:
                    self.publish()
                    continue
                with client:
                    try:
                        result = self.handle(client)
                    except (dbus.DBusException, OSError):
                        result = 'failed'
                    self.publish()
                    try:
                        client.sendall(result.encode())
                    except OSError:
                        pass


def main():
    os.umask(0o077)
    mode = sys.argv[1]
    if mode == 'setup':
        setup(Manager())
        return
    config = json.loads(CONFIG.read_text())
    if mode == 'boot':
        boot(Manager(), config['uuid'])
    elif mode == 'serve':
        Server(Manager(), config).run(sys.argv[2])
    else:
        raise ValueError()


if __name__ == '__main__':
    try:
        main()
    except Exception as exc:
        # D-Bus error messages may include connection settings.
        sys.exit('Network operation failed: ' + type(exc).__name__)
