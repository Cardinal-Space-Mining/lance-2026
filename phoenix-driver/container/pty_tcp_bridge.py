"""Expose a TCP serial stream (a CANable served from the mac) as a local
pseudo-terminal, so slcand can attach to it like /dev/ttyACM0.

usage: pty_tcp_bridge.py HOST PORT LINK_PATH

Creates a symlink LINK_PATH -> /dev/pts/N once the mac answers (waits up to
30 s), then shuttles bytes. If the connection drops (the CANable was
unplugged, or the server on the mac restarted), the terminal stays, so slcand
and the CAN interface keep running: what slcand writes meanwhile is dropped,
the bridge reconnects every half second, and it repeats slcand's setup
(bitrate, open) to the adapter, which comes back closed.
"""
import os
import selectors
import socket
import sys
import time
import tty

FIRST_CONNECT_TIMEOUT_S = 30.0
RECONNECT_PERIOD_S = 0.5
# slcan frame commands; anything else slcand sends is a setting
FRAME_COMMANDS = b'tTrR'
OPEN_COMMANDS = b'OL'
CLOSE_COMMAND = b'C'


class SlcanSetup:
    """The adapter settings slcand sent (bitrate, how the channel was opened),
    to repeat to an adapter that comes back."""

    def __init__(self):
        self.pending = b''
        self.bitrate_command = None
        self.open_command = None

    def watch(self, data):
        self.pending += data
        *commands, self.pending = self.pending.split(b'\r')
        for command in commands:
            self.record(command)

    def record(self, command):
        letter = command[:1]
        if not letter or letter in FRAME_COMMANDS:
            return
        if letter in b'Ss':
            self.bitrate_command = command
        elif letter in OPEN_COMMANDS:
            self.open_command = command
        elif letter == CLOSE_COMMAND:
            self.open_command = None

    def replay(self):
        commands = [CLOSE_COMMAND]
        if self.bitrate_command:
            commands.append(self.bitrate_command)
        if self.open_command:
            commands.append(self.open_command)
        return b''.join(command + b'\r' for command in commands)


class Bridge:
    def __init__(self, host, port, link_path):
        self.host = host
        self.port = port
        self.link_path = link_path
        self.connection = None
        self.controller = None
        self.setup = SlcanSetup()
        self.selector = selectors.DefaultSelector()

    def log(self, text):
        print('bridge %s:%d: %s' % (self.host, self.port, text), flush=True)

    def connect(self, timeout):
        try:
            connection = socket.create_connection((self.host, self.port), timeout=timeout)
        except OSError:
            return False
        connection.settimeout(None)
        connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.connection = connection
        self.selector.register(connection, selectors.EVENT_READ, 'tcp')
        return True

    def connectFirst(self):
        deadline = time.monotonic() + FIRST_CONNECT_TIMEOUT_S
        while not self.connect(2.0):
            if time.monotonic() > deadline:
                sys.exit('bridge: no CANable served at %s:%d' % (self.host, self.port))
            time.sleep(RECONNECT_PERIOD_S)

    def openTerminal(self):
        self.controller, terminal = os.openpty()
        tty.setraw(terminal)
        terminal_path = os.ttyname(terminal)
        if os.path.lexists(self.link_path):
            os.unlink(self.link_path)
        os.symlink(terminal_path, self.link_path)
        self.selector.register(self.controller, selectors.EVENT_READ, 'pty')
        print('bridge %s:%d <-> %s (%s)' % (
            self.host, self.port, terminal_path, self.link_path), flush=True)

    def disconnect(self):
        self.selector.unregister(self.connection)
        self.connection.close()
        self.connection = None
        self.log('connection lost, reconnecting')

    def reconnect(self):
        if not self.connect(RECONNECT_PERIOD_S):
            return
        try:
            self.connection.sendall(self.setup.replay())
        except OSError:
            self.disconnect()
            return
        self.log('reconnected')

    def fromAdapter(self):
        try:
            data = self.connection.recv(4096)
        except OSError:
            data = b''
        if not data:
            self.disconnect()
            return
        os.write(self.controller, data)

    def fromSlcand(self):
        """False if the terminal can't be read any more."""
        try:
            data = os.read(self.controller, 4096)
        except OSError:
            return False
        self.setup.watch(data)
        if self.connection is not None:
            try:
                self.connection.sendall(data)
            except OSError:
                self.disconnect()
        return True

    def run(self):
        self.connectFirst()
        self.openTerminal()
        next_attempt = 0.0
        try:
            while True:
                if self.connection is None and time.monotonic() >= next_attempt:
                    self.reconnect()
                    next_attempt = time.monotonic() + RECONNECT_PERIOD_S
                timeout = None if self.connection is not None else RECONNECT_PERIOD_S
                for key, _ in self.selector.select(timeout):
                    if key.data == 'tcp' and self.connection is not None:
                        self.fromAdapter()
                    elif key.data == 'pty' and not self.fromSlcand():
                        return
        finally:
            os.unlink(self.link_path)


def main():
    host, port, link_path = sys.argv[1], int(sys.argv[2]), sys.argv[3]
    Bridge(host, port, link_path).run()


if __name__ == '__main__':
    main()
