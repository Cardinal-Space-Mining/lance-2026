"""Expose a TCP serial stream (a CANable served from the mac) as a local
pseudo-terminal, so slcand can attach to it like /dev/ttyACM0.

usage: pty_tcp_bridge.py HOST PORT LINK_PATH
Creates a symlink LINK_PATH -> /dev/pts/N and shuttles bytes until either
side closes.
"""
import os
import selectors
import socket
import sys
import time
import tty

CONNECT_TIMEOUT_S = 30.0


def main():
    host, port, link_path = sys.argv[1], int(sys.argv[2]), sys.argv[3]
    deadline = time.monotonic() + CONNECT_TIMEOUT_S
    while True:
        try:
            connection = socket.create_connection((host, port), timeout=2.0)
            break
        except OSError as error:
            if time.monotonic() > deadline:
                sys.exit('bridge: no CANable served at %s:%d (%s)' % (host, port, error))
            time.sleep(0.5)
    connection.settimeout(None)
    connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    controller, terminal = os.openpty()
    tty.setraw(terminal)
    terminal_path = os.ttyname(terminal)
    if os.path.lexists(link_path):
        os.unlink(link_path)
    os.symlink(terminal_path, link_path)
    print('bridge %s:%d <-> %s (%s)' % (host, port, terminal_path, link_path), flush=True)

    selector = selectors.DefaultSelector()
    selector.register(connection, selectors.EVENT_READ, 'tcp')
    selector.register(controller, selectors.EVENT_READ, 'pty')
    try:
        while True:
            for key, _ in selector.select():
                if key.data == 'tcp':
                    data = connection.recv(4096)
                    if not data:
                        return
                    os.write(controller, data)
                else:
                    try:
                        data = os.read(controller, 4096)
                    except OSError:
                        return
                    connection.sendall(data)
    finally:
        os.unlink(link_path)


if __name__ == '__main__':
    main()
