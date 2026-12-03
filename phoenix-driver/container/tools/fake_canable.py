"""A fake CANable (slcan firmware) served over TCP, for testing a serial-over-
network bridge without a real bus. Answers slcan commands with CR, replies to
each frame the host sends with the same data on id + 1 (like a motor's status
reply), and optionally streams a background frame at a fixed rate.

usage: fake_canable.py HOST PORT [STREAM_HZ] [listen]
With "listen" it only counts the frames it receives, by id, and replies to
nothing (prints the counts every 5 s).
"""
import errno
import socket
import sys
import threading
import time

BIND_TIMEOUT_S = 60.0


def serve(connection, stream_hz, listen_only=False):
    counts = {}
    last_report = [time.monotonic()]
    connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    send_lock = threading.Lock()
    is_open = threading.Event()
    stats = {'received': 0, 'replied': 0, 'streamed': 0}

    def send(text):
        with send_lock:
            connection.sendall(text.encode())

    def stream():
        period = 1.0 / stream_hz
        next_time = time.monotonic()
        count = 0
        while True:
            is_open.wait()
            next_time += period
            delay = next_time - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            try:
                send('t7F18%016X\r' % count)
            except OSError:
                return
            count += 1
            stats['streamed'] = count

    if stream_hz > 0:
        threading.Thread(target=stream, daemon=True).start()

    buffer = b''
    while True:
        data = connection.recv(4096)
        if not data:
            break
        buffer += data
        while b'\r' in buffer:
            line, buffer = buffer.split(b'\r', 1)
            text = line.decode(errors='replace')
            if not text:
                continue
            kind = text[0]
            if kind == 'O':
                is_open.set()
                send('\r')
            elif kind == 'C':
                is_open.clear()
                send('\r')
            elif kind in 'SsVvNFZ':
                send('\r')
            elif kind in 'tT' and listen_only:
                stats['received'] += 1
                identifier = text[1:4] if kind == 't' else text[1:9]
                counts[identifier] = counts.get(identifier, 0) + 1
                if time.monotonic() - last_report[0] > 5.0:
                    last_report[0] = time.monotonic()
                    print('frames %d, by id: %s' % (stats['received'], dict(sorted(counts.items()))), flush=True)
            elif kind == 't':
                stats['received'] += 1
                identifier = int(text[1:4], 16)
                send('t%03X%s\r' % ((identifier + 1) & 0x7FF, text[4:]))
                stats['replied'] += 1
            elif kind == 'T':
                stats['received'] += 1
                identifier = int(text[1:9], 16)
                send('T%08X%s\r' % ((identifier + 1) & 0x1FFFFFFF, text[9:]))
                stats['replied'] += 1
            else:
                send('\a')
    print('connection closed:', stats, flush=True)


def listen(host, port):
    """Binds once the address exists: the mac's end of the container network
    (192.168.64.1) only appears while a container is running."""
    deadline = time.monotonic() + BIND_TIMEOUT_S
    while True:
        try:
            return socket.create_server((host, port), reuse_port=False)
        except OSError as error:
            if error.errno != errno.EADDRNOTAVAIL or time.monotonic() > deadline:
                raise
            time.sleep(0.5)


def main():
    host, port = sys.argv[1], int(sys.argv[2])
    stream_hz = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0
    listen_only = len(sys.argv) > 4 and sys.argv[4] == 'listen'
    server = listen(host, port)
    print('fake CANable on %s:%d, streaming %.0f Hz' % (host, port, stream_hz), flush=True)
    while True:
        connection, address = server.accept()
        print('connected from', address, flush=True)
        serve(connection, stream_hz, listen_only)


if __name__ == '__main__':
    main()
