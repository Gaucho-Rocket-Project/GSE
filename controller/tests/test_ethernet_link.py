"""UDP transport tests; skipped when the Qt native libraries are unavailable."""

import os
import sys
import time
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

try:
    from PySide6.QtCore import QCoreApplication
    from PySide6.QtNetwork import QUdpSocket
    from ethernet_link import EthernetLink
    QT_IMPORT_ERROR = None
except (ImportError, OSError) as exc:
    QT_IMPORT_ERROR = exc


@unittest.skipIf(QT_IMPORT_ERROR is not None, f"PySide6 or native Qt libraries not installed: {QT_IMPORT_ERROR}")
class EthernetLinkTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QCoreApplication.instance() or QCoreApplication([])

    def setUp(self):
        self.link = EthernetLink()
        self.receiver = QUdpSocket()
        self.assertTrue(self.receiver.bind(0))
        self.received = []
        self.responses = []
        self.receiver.readyRead.connect(self._read)

    def tearDown(self):
        self.link.close()
        self.receiver.close()

    def _read(self):
        while self.receiver.hasPendingDatagrams():
            data, host, port = self.receiver.readDatagram(512)
            self.received.append((bytes(data), host.toString(), port))

    def _spin_until(self, predicate, timeout=2.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.app.processEvents()
            if predicate():
                return True
            time.sleep(0.005)
        self.app.processEvents()
        return predicate()

    def test_bind_ping_retries_and_close(self):
        ok, error = self.link.open("127.0.0.1", self.receiver.localPort(), 0)
        self.assertTrue(ok, error)
        self.assertTrue(self.link.is_open())
        self.assertTrue(self._spin_until(lambda: len(self.received) >= 3))
        self.assertTrue(all(item[0] == b"PING\n" for item in self.received[:3]))
        self.link.close()
        self.assertFalse(self.link.is_open())

    def test_same_token_retries_and_response_dispatch(self):
        ok, error = self.link.open("127.0.0.1", self.receiver.localPort(), 0)
        self.assertTrue(ok, error)
        ok, error = self.link.send_line("ALL_OFF")
        self.assertTrue(ok, error)
        self.assertTrue(self._spin_until(lambda: len(self.received) >= 4))
        commands = [item[0] for item in self.received if item[0].startswith(b"RCK1")]
        self.assertEqual(len(commands), 3)
        self.assertTrue(all(item == commands[0] for item in commands))

        self.link.line_received.connect(self.responses.append)
        self.assertTrue(self.receiver.writeDatagram(
            b"PONG\n", self.received[0][1], self.received[0][2]
        ) >= 0)
        self.assertTrue(self._spin_until(lambda: self.responses == ["PONG"]))

    def test_final_flush_retries_before_close(self):
        ok, error = self.link.open("127.0.0.1", self.receiver.localPort(), 0)
        self.assertTrue(ok, error)
        ok, error = self.link.send_line("ALL_OFF")
        self.assertTrue(ok, error)
        self.link.flush()
        self.assertTrue(self._spin_until(lambda: len(self.received) >= 4))
        commands = [item[0] for item in self.received if item[0].startswith(b"RCK1")]
        self.assertEqual(len(commands), 3)
        self.assertTrue(all(item == commands[0] for item in commands))

    def test_invalid_configuration_is_rejected(self):
        ok, _ = self.link.open("not-an-ip", 14551, 0)
        self.assertFalse(ok)
        self.assertFalse(self.link.is_open())
        ok, _ = self.link.open("127.0.0.1", 0, 0)
        self.assertFalse(ok)


if __name__ == "__main__":
    unittest.main()
