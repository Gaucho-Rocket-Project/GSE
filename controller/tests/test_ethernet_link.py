"""TCP transport tests; skipped when Qt native libraries are unavailable."""

import os
import sys
import time
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

try:
    from PySide6.QtCore import QCoreApplication
    from PySide6.QtNetwork import QHostAddress, QTcpServer, QTcpSocket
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
        self.server = QTcpServer()
        self.assertTrue(self.server.listen(QHostAddress.LocalHost, 0))
        self.peer = None
        self.received = bytearray()
        self.responses = []
        self.server.newConnection.connect(self._accept)
        self.link.line_received.connect(self.responses.append)

    def tearDown(self):
        self.link.close()
        if self.peer is not None:
            self.peer.close()
        self.server.close()

    def _accept(self):
        self.peer = self.server.nextPendingConnection()
        self.peer.readyRead.connect(self._read)

    def _read(self):
        if self.peer is not None:
            self.received.extend(bytes(self.peer.readAll()))

    def _spin_until(self, predicate, timeout=2.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.app.processEvents()
            if predicate():
                return True
            time.sleep(0.005)
        self.app.processEvents()
        return predicate()

    def _open(self):
        ok, error = self.link.open("127.0.0.1", self.server.serverPort())
        self.assertTrue(ok, error)
        self.assertTrue(self._spin_until(lambda: self.peer is not None))

    def test_connect_ping_and_close(self):
        self._open()
        self.assertTrue(self.link.is_open())
        ok, error = self.link.send_line("PING")
        self.assertTrue(ok, error)
        self.assertTrue(self._spin_until(lambda: self.received == b"PING\n"))
        self.link.close()
        self.assertFalse(self.link.is_open())

    def test_command_written_once_and_response_stream_dispatch(self):
        self._open()
        ok, error = self.link.send_line("ALL_OFF")
        self.assertTrue(ok, error)
        self.assertTrue(self._spin_until(lambda: len(self.received) >= 18))
        self.assertEqual(len(self.received), 18)
        self.assertTrue(self.received.startswith(b"RCK1"))

        self.peer.write(b"PO")
        self.peer.flush()
        self.app.processEvents()
        self.assertEqual(self.responses, [])
        self.peer.write(b"NG\n")
        self.peer.flush()
        self.assertTrue(self._spin_until(lambda: self.responses == ["PONG"]))

    def test_final_flush_before_close(self):
        self._open()
        ok, error = self.link.send_line("ALL_OFF")
        self.assertTrue(ok, error)
        self.link.flush()
        self.assertTrue(self._spin_until(lambda: len(self.received) == 18))

    def test_invalid_configuration_is_rejected(self):
        ok, _ = self.link.open("not-an-ip", 14551)
        self.assertFalse(ok)
        self.assertFalse(self.link.is_open())
        ok, _ = self.link.open("127.0.0.1", 0)
        self.assertFalse(ok)


if __name__ == "__main__":
    unittest.main()
