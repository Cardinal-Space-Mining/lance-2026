"""Expose a TCP serial stream (a CANable served from the mac) as a local
pseudo-terminal, so slcand can attach to it like /dev/ttyACM0.

usage: pty_tcp_bridge.py HOST PORT LINK_PATH

Creates a symlink LINK_PATH -> /dev/pts/N once the mac answers (waits up to
30 s), then shuttles bytes. If the connection drops (the CANable was
unplugged, or the server on the mac restarted), the terminal stays, so slcand
and the CAN interface keep running: what slcand writes meanwhile is dropped,
the bridge reconnects every half second, and it repeats slcand's setup
(bitrate, open) to the adapter, which comes back closed. A CANable that was
just plugged in can miss those commands while it starts, so the bridge
repeats them until the adapter answers (slcan answers each command with a
carriage return; CAN frames, which only come once it's open, count too).

A CANable can also stop taking part in the bus without going away: after
its CAN wires were pulled and reconnected while sending, it neither sent nor
received until its channel was closed and opened again (its firmware doesn't
recover from bus-off by itself). So when an adapter that was receiving goes
quiet while slcand keeps sending frames to it, the bridge reopens its channel
(the same setup again), once a second until frames arrive. While the wires
are off that does nothing; once they're back the adapter takes part again,
and anything it had queued meanwhile is dropped rather than sent late.
"""
import os
import re
import selectors
import socket
import sys
import time
import tty

FIRST_CONNECT_TIMEOUT_S = 30.0
RECONNECT_PERIOD_S = 0.5
# Repeat the setup until the adapter has answered this many carriage returns
# (one per command: close, bitrate, open), every REPLAY_PERIOD_S
REPLAY_PERIOD_S = 0.5
MAX_REPLAYS = 20
# Reopen an adapter's channel when nothing has come from it for this long
# while slcand was sending frames to it
SILENCE_REOPEN_S = 1.0

# A CAN frame in slcan text: t, T, r or R at the start of a line (a line can
# also follow the bell an adapter answers a failed command with)
FRAME_START = re.compile(rb'(?:^|[\r\a])[tTrR]')


def carriesFrame(data):
    """Whether this piece of slcan text holds the start of a CAN frame."""
    return FRAME_START.search(data) is not None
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

    def numCommands(self):
        return 1 + (self.bitrate_command is not None) + (self.open_command is not None)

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
        # after a reconnect: answers still expected from the adapter, when the
        # setup was last sent, and how many times
        self.answers_needed = 0
        self.replayed_s = 0.0
        self.num_replays = 0
        # receive watchdog: when a frame last came from the adapter, whether
        # one has since this connection began, whether slcand sent frames
        # since, and the reopens in the current silence
        self.received_s = 0.0
        self.has_received = False
        self.sent_frames = False
        self.num_reopens = 0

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
        self.num_replays = 0
        self.has_received = False
        self.sent_frames = False
        self.log('reconnected')
        self.sendSetup()

    def sendSetup(self):
        try:
            self.connection.sendall(self.setup.replay())
        except OSError:
            self.disconnect()
            return
        self.answers_needed = self.setup.numCommands()
        self.replayed_s = time.monotonic()
        self.num_replays += 1

    def checkSetupAnswered(self):
        """Send the setup again if the adapter hasn't answered it in time."""
        if self.connection is None or self.answers_needed <= 0:
            return
        if time.monotonic() - self.replayed_s < REPLAY_PERIOD_S:
            return
        if self.num_replays >= MAX_REPLAYS:
            self.log('the adapter doesn\'t answer its setup; giving up')
            self.answers_needed = 0
            return
        self.sendSetup()

    def checkSilence(self):
        """Reopen the adapter's channel if it stopped receiving while frames
        were sent to it (bus-off after its CAN wires were pulled)."""
        if self.connection is None or not self.has_received \
                or not self.sent_frames:
            return
        now = time.monotonic()
        if now - self.received_s < SILENCE_REOPEN_S \
                or now - self.replayed_s < SILENCE_REOPEN_S:
            return
        if self.num_reopens == 0:
            self.log('the adapter went quiet while sending: reopening its '
                     'channel until frames arrive')
        self.num_reopens += 1
        self.num_replays = 0
        self.sent_frames = False
        self.sendSetup()

    def fromAdapter(self):
        try:
            data = self.connection.recv(4096)
        except OSError:
            data = b''
        if not data:
            self.disconnect()
            return
        if carriesFrame(data):
            self.received_s = time.monotonic()
            self.has_received = True
            if self.num_reopens:
                self.log('the adapter receives again (channel reopened %d '
                         'times)' % self.num_reopens)
                self.num_reopens = 0
        if self.answers_needed > 0:
            self.answers_needed -= data.count(b'\r')
            if self.answers_needed <= 0 and self.num_replays > 1:
                self.log('the adapter answered its setup after %d tries'
                         % self.num_replays)
        os.write(self.controller, data)

    def fromSlcand(self):
        """False if the terminal can't be read any more."""
        try:
            data = os.read(self.controller, 4096)
        except OSError:
            return False
        self.setup.watch(data)
        if carriesFrame(data):
            self.sent_frames = True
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
                self.checkSetupAnswered()
                self.checkSilence()
                if self.connection is None:
                    timeout = RECONNECT_PERIOD_S
                elif self.answers_needed > 0 or self.has_received:
                    timeout = REPLAY_PERIOD_S / 5
                else:
                    timeout = None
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
