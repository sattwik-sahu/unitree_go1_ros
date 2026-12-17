"""The robot's side of the UDP link: take the newest command, answer the sender."""

from __future__ import annotations

from collections.abc import Callable
import socket
from typing import Generic, TypeVar

Command = TypeVar('Command')

LOW_PORT = 8007
HIGH_PORT = 8082


class Endpoint(Generic[Command]):
    """A non-blocking UDP port, like the robot's motion controller.

    ``poll()`` drains the socket and keeps the newest valid command. States go
    back to whoever sent it, so the driver's ``robot_ip`` only has to reach
    this machine.
    """

    def __init__(self, port: int, decode: Callable[[bytes], Command | None], host: str = '0.0.0.0'):
        self.port = port
        self._decode = decode
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._socket.bind((host, port))
        self._socket.setblocking(False)
        self.peer: tuple[str, int] | None = None
        self.command: Command | None = None
        self.received = 0
        self.rejected = 0

    def poll(self) -> bool:
        """Read every waiting packet. True if a new command arrived."""
        fresh = False
        while True:
            try:
                packet, peer = self._socket.recvfrom(2048)
            except BlockingIOError:
                return fresh
            command = self._decode(packet)
            if command is None:
                self.rejected += 1
                continue
            self.command, self.peer, fresh = command, peer, True
            self.received += 1

    def send(self, packet: bytes) -> None:
        """Send ``packet`` to the last sender, if there is one."""
        if self.peer is not None:
            try:
                self._socket.sendto(packet, self.peer)
            except OSError:
                pass  # the driver went away; it will send again when it is back

    def close(self) -> None:
        """Release the port."""
        self._socket.close()
