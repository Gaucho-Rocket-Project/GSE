"""Qt UDP transport for the direct laptop -> Nucleo-H753ZI interface."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass

from PySide6.QtCore import QByteArray, QCoreApplication, QElapsedTimer, QObject, QThread, QTimer, Signal
from PySide6.QtNetwork import QHostAddress, QUdpSocket

from ethernet_protocol import ProtocolError, decode_response, encode_command


@dataclass
class _PendingDatagram:
    due_ms: int
    attempts_left: int
    data: bytes


class EthernetLink(QObject):
    """Small non-blocking UDP link with ESP-NOW-equivalent retries.

    A command is sent three times, 120 ms apart, using the same token each
    time.  The Nucleo's duplicate-token filter makes those retries idempotent.
    """

    line_received = Signal(str)
    error_occurred = Signal(str)

    TX_RETRIES = 3
    TX_RETRY_GAP_MS = 120
    MAX_PENDING = 32
    RETRY_BUDGET_MS = 150

    def __init__(self, parent: QObject | None = None) -> None:
        super().__init__(parent)
        self.socket = QUdpSocket(self)
        self.socket.readyRead.connect(self._on_ready_read)
        self.socket.errorOccurred.connect(self._on_socket_error)
        self.remote_host = QHostAddress()
        self.remote_port = 0
        self._clock = QElapsedTimer()
        self._pending: deque[_PendingDatagram] = deque()
        self._retry_timer = QTimer(self)
        self._retry_timer.setInterval(20)
        self._retry_timer.timeout.connect(self._flush_retries)

    def is_open(self) -> bool:
        return self.socket.state() == QUdpSocket.BoundState

    def open(self, host: str, remote_port: int, local_port: int) -> tuple[bool, str]:
        self.close()
        address = QHostAddress(host.strip())
        if address.isNull():
            return False, "Invalid Nucleo IPv4 address"
        if not 1 <= int(remote_port) <= 65535:
            return False, "Nucleo UDP port must be 1-65535"
        if not 0 <= int(local_port) <= 65535:
            return False, "Laptop UDP port must be 0-65535"

        if not self.socket.bind(QHostAddress.AnyIPv4, int(local_port)):
            return False, f"Could not bind UDP port {local_port}: {self.socket.errorString()}"

        self.remote_host = address
        self.remote_port = int(remote_port)
        self._clock.start()
        self._queue(b"PING\n")
        self._retry_timer.start()
        return True, ""

    def wait_for_writes(self, timeout_ms: int) -> None:
        """Drain kernel UDP writes before closing or changing interfaces."""
        deadline = QElapsedTimer()
        deadline.start()
        while self.socket.bytesToWrite() > 0 and deadline.elapsed() < timeout_ms:
            QCoreApplication.processEvents()
            self.socket.waitForBytesWritten(max(0, timeout_ms - deadline.elapsed()))

    def flush(self, budget_ms: int = RETRY_BUDGET_MS) -> None:
        """Deliver queued commands and retries for a bounded final flush.

        Disconnect handling calls this before closing the socket so ALL OFF
        has the same three same-token attempts as a normal transmission.
        """
        deadline = self._clock.elapsed() + budget_ms
        while self._pending and self.is_open():
            self._flush_retries()
            now = self._clock.elapsed()
            if not self._pending or now >= deadline:
                break
            QCoreApplication.processEvents()
            next_due = min(item.due_ms for item in self._pending)
            wait_ms = max(0, min(next_due, deadline) - now)
            if wait_ms:
                QThread.msleep(wait_ms)
        QCoreApplication.processEvents()

    def close(self) -> None:
        self._retry_timer.stop()
        self._pending.clear()
        self.socket.close()

    def send_line(self, line: str) -> tuple[bool, str]:
        if not self.is_open():
            return False, "Ethernet link is not bound"
        try:
            data = encode_command(line)
        except ProtocolError as exc:
            return False, str(exc)
        self._queue(data)
        return True, ""

    def _queue(self, data: bytes) -> None:
        if len(self._pending) >= self.MAX_PENDING:
            self._pending.popleft()
        self._pending.append(
            _PendingDatagram(
                due_ms=self._clock.elapsed(),
                attempts_left=self.TX_RETRIES,
                data=data,
            )
        )
        self._flush_retries()

    def _flush_retries(self) -> None:
        if not self.is_open():
            return
        now = self._clock.elapsed()
        for _ in range(len(self._pending)):
            item = self._pending.popleft()
            if item.due_ms > now:
                self._pending.append(item)
                continue
            if not self._write(item.data):
                self.error_occurred.emit(self.socket.errorString())
                return
            item.attempts_left -= 1
            if item.attempts_left > 0:
                item.due_ms = now + self.TX_RETRY_GAP_MS
                self._pending.append(item)

    def _write(self, data: bytes) -> bool:
        written = self.socket.writeDatagram(
            QByteArray(data), self.remote_host, self.remote_port
        )
        return written == len(data)

    def _on_ready_read(self) -> None:
        while self.socket.hasPendingDatagrams():
            datagram, _host, _port = self.socket.readDatagram(512)
            data = bytes(datagram)
            line = decode_response(data)
            if line is not None:
                self.line_received.emit(line)

    def _on_socket_error(self, _error) -> None:
        if self.socket.state() != QUdpSocket.BoundState:
            self.error_occurred.emit(self.socket.errorString())
