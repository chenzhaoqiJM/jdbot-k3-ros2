"""No system bus, ROS, radio or real credentials."""
import base64
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch
from nacl.public import Box, PrivateKey

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'network'))
import manager as m


class Tests(unittest.TestCase):
    @patch('manager.time.sleep')
    def test_boot(self, sleep):
        nm = Mock()
        nm.current.side_effect = [None, None, ('home', '10.0.0.1', 'home')]
        m.boot(nm, 'ap')
        nm.activate.assert_not_called()
        nm.current.side_effect = None
        nm.current.return_value = None
        sleep.reset_mock()
        m.boot(nm, 'ap')
        self.assertEqual(sleep.call_count, 40)
        nm.activate.assert_called_once_with('ap')
        props = m.profile(m.SSID, 'test-password', 'ap', True)
        self.assertEqual(bytes(props[m.WIFI]['ssid']), b'JDBot-K3')
        self.assertEqual(props['connection']['interface-name'], 'wlP4p1s0')
        self.assertFalse(props['connection']['autoconnect'])
        self.assertEqual(props['ipv4']['address-data'][0]['address'], '192.168.66.1')

    def test_rollback(self):
        nm = Mock()
        nm.current.side_effect = [('old', '', ''), None]
        nm.activate.side_effect = [False, True]
        self.assertEqual(m.change(nm, 'ap', 'new', {'connection': {}}), 'restored')
        nm.stage.return_value.Delete.assert_called_once()
        self.assertEqual([c.args[0] for c in nm.activate.call_args_list], ['new', 'old'])
        nm.current.side_effect = [('old', '', ''), None]
        nm.activate.side_effect = [False, False, True]
        self.assertEqual(m.change(nm, 'ap', 'new', None), 'fallback')
        nm.activate.assert_called_with('ap')

    def test_protocol(self):
        nm = Mock()
        nm.current.return_value = ('ap', m.ADDRESS, m.SSID)
        server = m.Server(nm, {'uuid': 'ap', 'admin': 'secret'})
        server.publish = Mock()
        client = Mock()

        def packet(code):
            data = dict(challenge=server.challenge, admin=code, action='join',
                        ssid='小车 WiFi', password='test-password')
            key = PrivateKey.generate()
            encrypted = Box(key, server.secret.public_key).encrypt(json.dumps(data).encode())
            return base64.b64encode(bytes(key.public_key) + encrypted)

        def request(buf, ack=b'go'):
            server.next_attempt = 0
            client.recv.side_effect = [buf, ack]
            return server.handle(client)

        self.assertEqual(request(packet('wrong')), 'auth')
        client.sendall.assert_not_called()
        old = packet('secret')
        self.assertEqual(request(old, b''), 'unsafe')
        self.assertEqual(request(old), 'auth')
        nm.stage.assert_not_called()
        nm.activate.assert_not_called()
        self.assertEqual(request(packet('secret')), 'ok')
        client.sendall.assert_called_with(b'ready')
        saved = nm.stage.return_value.Update.call_args.args[0]
        self.assertTrue(saved['connection']['autoconnect'])
        self.assertEqual(bytes(saved[m.WIFI]['ssid']).decode(), '小车 WiFi')


if __name__ == '__main__':
    unittest.main()
