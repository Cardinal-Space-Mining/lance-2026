#!/usr/bin/env python3
"""Serve CANables (slcan firmware) plugged into this mac over TCP, one port
per adapter, for the phoenix container: inside it, phoenix-entry.sh turns
each stream back into a SocketCAN interface with slcand.

macOS has the USB serial (CDC-ACM) driver built in, so a CANable shows up as
/dev/cu.usbmodem...; this finds each by its USB serial number, as
can_bringup.sh does on Linux.

usage: canable_serve.py [--bind ADDRESS] [--list | --bridges] [SERIAL=INTERFACE:PORT ...]

One client at a time per adapter. When the client goes away the adapter's
CAN channel is closed ("C"), so it stops taking part in the bus.
Standard library only (runs with macOS's /usr/bin/python3).
"""
import argparse
import os
import plistlib
import selectors
import socket
import subprocess
import sys
import termios
import threading
import time
import tty

CANABLE_VENDOR_ID = 0x16D0
CANABLE_PRODUCT_ID = 0x117E

# serial number -> (interface, TCP port); the table in can_bringup.sh
DEFAULT_ADAPTERS = {
    '206E31745230': ('canable_A', 47001),
    '206531765230': ('canable_B', 47002),
    '207B338D3630': ('canable_C', 47003),
}

# The container network's gateway on the mac (bridge100, vmnet)
DEFAULT_BIND_ADDRESS = '192.168.64.1'
RESCAN_PERIOD_S = 2.0
SLCAN_CLOSE = b'C\r'


def findCalloutDevice(entry):
    """The /dev/cu.* path below a USB device's registry entry, if any."""
    path = entry.get('IOCalloutDevice')
    if path:
        return path
    for child in entry.get('IORegistryEntryChildren', []):
        path = findCalloutDevice(child)
        if path:
            return path
    return None


def usbDevices(entries):
    """Every USB device in the registry entries and below them: `ioreg -r`
    returns a hub with the devices behind it as its children, not as
    entries of their own."""
    for entry in entries:
        if 'idVendor' in entry:
            yield entry
        yield from usbDevices(entry.get('IORegistryEntryChildren', []))


def findCanables():
    """{usb serial number: /dev/cu.* path} of the CANables plugged in."""
    output = subprocess.run(
        ['ioreg', '-a', '-l', '-r', '-c', 'IOUSBHostDevice'],
        capture_output=True, check=False).stdout
    if not output.strip():
        return {}
    devices = {}
    for entry in usbDevices(plistlib.loads(output)):
        if entry.get('idVendor') != CANABLE_VENDOR_ID \
                or entry.get('idProduct') != CANABLE_PRODUCT_ID:
            continue
        serial = entry.get('USB Serial Number') or entry.get('kUSBSerialNumberString')
        path = findCalloutDevice(entry)
        if serial and path:
            devices[serial] = path
    return devices


def openSerial(path):
    descriptor = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    tty.setraw(descriptor)
    attributes = termios.tcgetattr(descriptor)
    attributes[4] = attributes[5] = termios.B115200  # ignored by CDC-ACM
    termios.tcsetattr(descriptor, termios.TCSANOW, attributes)
    os.set_blocking(descriptor, True)
    return descriptor


class AdapterServer:
    """Serves one CANable on one TCP port while it is plugged in."""

    def __init__(self, serial, interface, bind_address, port):
        self.serial = serial
        self.interface = interface
        self.bind_address = bind_address
        self.port = port
        self.path = None
        self.thread = None

    def isRunning(self):
        return self.thread is not None and self.thread.is_alive()

    def start(self, path):
        self.path = path
        self.thread = threading.Thread(target=self.serve, daemon=True)
        self.thread.start()

    def log(self, text):
        print('[%s] %s' % (self.interface, text), flush=True)

    def serve(self):
        try:
            server = socket.create_server((self.bind_address, self.port))
        except OSError as error:
            self.log('cannot listen on %s:%d: %s' % (self.bind_address, self.port, error))
            time.sleep(RESCAN_PERIOD_S)
            return
        self.log('%s (serial %s) on %s:%d' % (
            self.path, self.serial, self.bind_address, self.port))
        try:
            while os.path.exists(self.path):
                server.settimeout(RESCAN_PERIOD_S)
                try:
                    connection, address = server.accept()
                except socket.timeout:
                    continue
                self.log('client %s:%d' % address)
                self.relay(connection)
                self.log('client gone')
        finally:
            server.close()
            self.log('unplugged')

    def relay(self, connection):
        connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        try:
            serial = openSerial(self.path)
        except OSError as error:
            self.log('cannot open %s: %s' % (self.path, error))
            connection.close()
            return
        selector = selectors.DefaultSelector()
        selector.register(connection, selectors.EVENT_READ, 'tcp')
        selector.register(serial, selectors.EVENT_READ, 'serial')
        try:
            while True:
                for key, _ in selector.select():
                    if key.data == 'tcp':
                        data = connection.recv(4096)
                        if not data:
                            return
                        os.write(serial, data)
                    else:
                        data = os.read(serial, 4096)
                        if not data:
                            return
                        connection.sendall(data)
        except OSError:
            return
        finally:
            try:
                os.write(serial, SLCAN_CLOSE)
            except OSError:
                pass
            os.close(serial)
            connection.close()


def parseAdapters(specs):
    if not specs:
        return dict(DEFAULT_ADAPTERS)
    adapters = {}
    for spec in specs:
        serial, rest = spec.split('=', 1)
        interface, port = rest.rsplit(':', 1)
        adapters[serial] = (interface, int(port))
    return adapters


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--bind', default=DEFAULT_BIND_ADDRESS)
    parser.add_argument('--list', action='store_true',
                        help='print the CANables plugged in and exit')
    parser.add_argument('--bridges', action='store_true',
                        help='print CAN_BRIDGES for the configured CANables '
                             'plugged in (interface=address:port ...) and exit')
    parser.add_argument('adapters', nargs='*', metavar='SERIAL=INTERFACE:PORT')
    arguments = parser.parse_args()
    adapters = parseAdapters(arguments.adapters)

    if arguments.list:
        for serial, path in sorted(findCanables().items()):
            print(serial, path, adapters.get(serial, ('(not configured)',))[0])
        return
    if arguments.bridges:
        print(' '.join('%s=%s:%d' % (adapters[serial][0], arguments.bind, adapters[serial][1])
                       for serial in sorted(findCanables()) if serial in adapters))
        return

    servers = {serial: AdapterServer(serial, interface, arguments.bind, port)
               for serial, (interface, port) in adapters.items()}
    reported = set()
    while True:
        try:
            plugged = findCanables()
        except Exception as error:  # a bad ioreg answer mustn't end the server
            print('cannot list the USB devices: %s' % error, flush=True)
            plugged = {}
        for serial, path in plugged.items():
            server = servers.get(serial)
            if server is None:
                if serial not in reported:
                    print('CANable %s at %s has no interface configured' % (serial, path),
                          flush=True)
                    reported.add(serial)
            elif not server.isRunning():
                server.start(path)
        time.sleep(RESCAN_PERIOD_S)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(130)
