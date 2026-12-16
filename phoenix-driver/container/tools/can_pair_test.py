#!/usr/bin/env python3
"""Test two CAN interfaces wired to the same bus (two CANables, CANH to CANH,
CANL to CANL, terminated): delivery both ways, round trip latency through an
echo on the second interface, throughput, and the error counters.

usage: can_pair_test.py [FIRST SECOND]   (default canable_A canable_B)

Runs inside the phoenix container (raw SocketCAN, standard library only), e.g.
from the mac:

    container run --rm --kernel <CAN kernel> --cap-add NET_ADMIN \
        -v <this folder>:/tools -e CAN_BRIDGES="canable_A=192.168.64.1:47001
        canable_B=192.168.64.1:47002" phoenix-driver:dev \
        python3 /tools/can_pair_test.py

with canable_serve.py running on the mac.
"""
import socket
import statistics
import struct
import subprocess
import sys
import threading
import time

FRAME = struct.Struct('=IB3x8s')


def openBus(interface, timeout=1.0):
    bus = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    bus.bind((interface,))
    bus.settimeout(timeout)
    return bus


def send(bus, can_id, data):
    bus.send(FRAME.pack(can_id, len(data), data.ljust(8, b'\0')))


def receive(bus):
    can_id, length, data = FRAME.unpack(bus.recv(16))
    return can_id & socket.CAN_EFF_MASK, data[:length]


def delivery(sender_name, receiver_name, count=200):
    sender, receiver = openBus(sender_name), openBus(receiver_name)
    got = []

    def collect():
        try:
            while len(got) < count:
                got.append(receive(receiver))
        except socket.timeout:
            pass
    thread = threading.Thread(target=collect)
    thread.start()
    time.sleep(0.1)
    for index in range(count):
        send(sender, 0x123, struct.pack('<IHxx', index, 0xBEEF))
        time.sleep(0.001)
    thread.join()
    in_order = [struct.unpack('<I', data[:4])[0] for can_id, data in got if can_id == 0x123]
    ok = in_order == list(range(count))
    print('%s -> %s: %d/%d received%s' % (sender_name, receiver_name, len(in_order), count,
                                          ', in order' if ok else ', NOT in order'), flush=True)
    sender.close()
    receiver.close()
    return ok


def roundTrip(sender_name, echo_name, count=2000, background_rate=0):
    sender, echo = openBus(sender_name), openBus(echo_name, timeout=0.5)
    stop = threading.Event()

    def echoLoop():
        while not stop.is_set():
            try:
                can_id, data = receive(echo)
            except socket.timeout:
                continue
            if can_id == 0x200:
                send(echo, 0x201, data)
    echo_thread = threading.Thread(target=echoLoop, daemon=True)
    echo_thread.start()

    background = None
    if background_rate:
        background_bus = openBus(echo_name)

        def backgroundLoop():
            period = 1.0 / background_rate
            next_time = time.perf_counter()
            while not stop.is_set():
                send(background_bus, 0x300, b'\xAA' * 8)
                next_time += period
                delay = next_time - time.perf_counter()
                if delay > 0:
                    time.sleep(delay)
        background = threading.Thread(target=backgroundLoop, daemon=True)
        background.start()

    times, lost = [], 0
    for index in range(count):
        payload = struct.pack('<I', index)
        start = time.perf_counter()
        send(sender, 0x200, payload)
        deadline = start + 0.1
        while True:
            try:
                sender.settimeout(max(deadline - time.perf_counter(), 0.0001))
                can_id, data = receive(sender)
            except socket.timeout:
                lost += 1
                break
            if can_id == 0x201 and data == payload:
                times.append((time.perf_counter() - start) * 1000)
                break
    stop.set()
    echo_thread.join()
    if background:
        background.join()
    times.sort()
    label = ' with %d frames/s of other traffic' % background_rate if background_rate else ''
    if times:
        print('round trip %s -> %s -> %s%s: %d, lost %d, median %.2f ms, p99 %.2f ms, max %.2f ms'
              % (sender_name, echo_name, sender_name, label, len(times), lost,
                 statistics.median(times), times[int(len(times) * 0.99) - 1], times[-1]),
              flush=True)
    else:
        print('round trip%s: nothing came back' % label, flush=True)
    sender.close()
    echo.close()


def throughput(sender_name, receiver_name, rate, seconds=3.0):
    sender, receiver = openBus(sender_name), openBus(receiver_name, timeout=1.0)
    count = int(rate * seconds)
    got = [0]
    last_index = [-1]
    out_of_order = [0]

    def collect():
        try:
            while got[0] < count:
                can_id, data = receive(receiver)
                if can_id != 0x400:
                    continue
                index = struct.unpack('<I', data[:4])[0]
                if index <= last_index[0]:
                    out_of_order[0] += 1
                last_index[0] = index
                got[0] += 1
        except socket.timeout:
            pass
    thread = threading.Thread(target=collect)
    thread.start()
    time.sleep(0.1)
    period = 1.0 / rate
    start = next_time = time.perf_counter()
    for index in range(count):
        send(sender, 0x400, struct.pack('<IHH', index, 0, 0))
        next_time += period
        delay = next_time - time.perf_counter()
        if delay > 0:
            time.sleep(delay)
    elapsed = time.perf_counter() - start
    thread.join()
    print('%s -> %s at %d frames/s (sent in %.2f s): %d/%d received, %d lost, %d out of order'
          % (sender_name, receiver_name, rate, elapsed, got[0], count, count - got[0],
             out_of_order[0]), flush=True)
    sender.close()
    receiver.close()


def linkStats(interface):
    output = subprocess.run(['ip', '-s', '-d', 'link', 'show', interface],
                            capture_output=True, text=True).stdout
    print(output, flush=True)


def main():
    first, second = sys.argv[1:3] if len(sys.argv) > 2 else ('canable_A', 'canable_B')
    delivery(first, second)
    delivery(second, first)
    roundTrip(first, second)
    roundTrip(first, second, background_rate=1000)
    for rate in (1000, 2000, 4000, 6000):
        throughput(first, second, rate)
    linkStats(first)
    linkStats(second)


if __name__ == '__main__':
    main()
