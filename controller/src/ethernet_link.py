"""Qt TCP transport for the direct laptop -> Nucleo-H753ZI link."""

from __future__ import annotations

from PySide6.QtCore import QByteArray, QElapsedTimer, QObject, Signal
from PySide6.QtNetwork import QAbstractSocket, QHostAddress, QTcpSocket

from ethernet_protocol import ProtocolError, ResponseStreamDecoder, encode_command


class EthernetLink(QObject):
    """TCP client for the Nucleo command and telemetry stream.

    TCP provides ordered, reliable delivery, so commands are written once and
    are not retransmitted at the application layer. Existing
    command/ACK/telemetry binary layouts remain unchanged.
    """

    line_received = Signal(str)
    error_occurred = Signal(str)

    def __init__(self, parent: QObject | None = None) -> None:
        super().__init__(parent)
        self.socket = QTcpSocket(self)
        self.socket.readyRead.connect(self._on_ready_read)
        self.socket.errorOccurred.connect(self._on_socket_error)
        self.socket.disconnected.connect(self._on_disconnected)
        self._decoder = ResponseStreamDecoder()
        self._closing = False

    def is_open(self) -> bool:
        return self.socket.state() == QAbstractSocket.ConnectedState

    def open(self, host: str, remote_port: int) -> tuple[bool, str]:
        self.close()
        address = QHostAddress(host.strip())
        if address.isNull():
            return False, "Invalid Nucleo IPv4 address"
        if not 1 <= int(remote_port) <= 65535:
            return False, "Nucleo TCP port must be 1-65535"

        self._closing = False
        self.socket.connectToHost(address, int(remote_port))
        if not self.socket.waitForConnected(2000):
            return False, f"Could not connect to {host}:{remote_port}: {self.socket.errorString()}"
        self._decoder.reset()
        return True, ""

    def flush(self, budget_ms: int = 250) -> None:
        """Wait briefly for queued TCP bytes to be accepted by the socket."""
        if not self.is_open():
            return
        self.socket.flush()
        timer = QElapsedTimer()
        timer.start()
        while self.socket.bytesToWrite() > 0 and timer.elapsed() < budget_ms:
            if not self.socket.waitForBytesWritten(max(1, budget_ms - timer.elapsed())):
                break

    def close(self) -> None:
        self._closing = True
        self._decoder.reset()
        if self.socket.state() == QAbstractSocket.UnconnectedState:
            return
        self.socket.disconnectFromHost()
        if self.socket.state() != QAbstractSocket.UnconnectedState:
            self.socket.waitForDisconnected(250)
        if self.socket.state() != QAbstractSocket.UnconnectedState:
            self.socket.abort()

    def send_line(self, line: str) -> tuple[bool, str]:
        if not self.is_open():
            return False, "TCP link is not connected"
        try:
            data = encode_command(line)
        except ProtocolError as exc:
            return False, str(exc)
        written = self.socket.write(QByteArray(data))
        if written != len(data):
            return False, self.socket.errorString() or "TCP write failed"
        self.socket.flush()
        return True, ""

    def _on_ready_read(self) -> None:
        for line in self._decoder.feed(bytes(self.socket.readAll())):
            self.line_received.emit(line)

    def _on_socket_error(self, _error) -> None:
        if self.socket.state() != QAbstractSocket.ConnectedState:
            self.error_occurred.emit(self.socket.errorString())

    def _on_disconnected(self) -> None:
        self._decoder.reset()
        if not self._closing:
            self.error_occurred.emit("TCP connection closed by Nucleo")
