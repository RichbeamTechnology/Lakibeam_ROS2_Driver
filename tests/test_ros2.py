#!/usr/bin/env python3
"""Test real ROS 2 messages using synthetic UDP, a capture, or live stdin.

No device control requests. --live-stdin consumes flat 1206-byte packets forwarded
from a connected sensor. Use a private ROS_DOMAIN_ID when running tests.
"""
import argparse
import json
import math
import os
import select
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan, PointCloud2


def packet(angle, step, stamp, empty=False):
    data = bytearray(1206)
    for block in range(12):
        struct.pack_into('<HH', data, block * 100, 0xeeff, (angle + block * 16 * step) % 36000)
        for channel in range(16):
            struct.pack_into('<HB', data, block * 100 + 4 + channel * 6,
                             0 if empty else 500, 42)
    struct.pack_into('<IBB', data, 1200, stamp % 3600000000, 0x37, 0x40)
    return bytes(data)


def free_port():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
        udp.bind(('127.0.0.1', 0))
        return udp.getsockname()[1]


def stop(process):
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(4)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
            raise AssertionError('driver failed to exit without UDP traffic')
    assert process.returncode == 0, 'driver exit status: ' + str(process.returncode)


def check(observer, executable, kind='both', step=8, reliability='reliable',
          inverted=False, offset=0.0, empty=False, packets=None, live=False, launch_file=None):
    port = free_port()
    suffix = str(port)
    scan_topic, pcd_topic = '/test_scan_' + suffix, '/test_pcd_' + suffix
    messages = {'scan': [], 'pcd': []}
    subscriptions = []
    # Default reliable publisher must satisfy BOTH subscriber reliability policies.
    policies = [ReliabilityPolicy.BEST_EFFORT]
    if reliability == 'reliable':
        policies.append(ReliabilityPolicy.RELIABLE)
    reliable_seen = []
    for output, topic, msg_type in [('scan', scan_topic, LaserScan), ('pcd', pcd_topic, PointCloud2)]:
        if kind not in (output, 'both'):
            continue
        for policy in policies:
            target = messages[output] if policy == policies[0] else reliable_seen
            subscriptions.append(observer.create_subscription(
                msg_type, topic, target.append, QoSProfile(depth=50, reliability=policy)))
    params = {'hostip': '127.0.0.1', 'sensorip': '127.0.0.1', 'port': port,
              'output_type': kind, 'scan_topic': scan_topic, 'pcd_topic': pcd_topic,
              'inverted': str(inverted).lower(), 'angle_offset': float(offset),
              'qos_reliability': reliability}
    command = [executable, '--ros-args', '-r', '__node:=test_1h_' + suffix]
    for key, value in params.items():
        command += ['-p', '{}:={}'.format(key, value)]
    if launch_file:
        command = ['ros2', 'launch', 'lakibeam1', launch_file]
        command += ['{}:={}'.format(key, value) for key, value in params.items()]
    log = tempfile.TemporaryFile(mode='w+t')
    process = subprocess.Popen(command, stdout=log, stderr=log)
    done = threading.Event()
    sender = None
    errors = []
    received = [0]
    started = time.time()
    try:
        deadline = time.monotonic() + 10
        topic = pcd_topic if kind == 'pcd' else scan_topic
        while observer.count_publishers(topic) == 0:
            rclpy.spin_once(observer, timeout_sec=.05)
            assert process.poll() is None
            assert time.monotonic() < deadline, 'DDS publisher discovery timed out'
        settle = time.monotonic() + .4
        while time.monotonic() < settle:
            rclpy.spin_once(observer, timeout_sec=.02)

        def send():
            try:
                with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
                    target = ('127.0.0.1', port)
                    seed = packet(3072, step, 1000)
                    # Invalid and diagnostic packets must not poison subsequent RX.
                    diagnostic = bytearray(seed)
                    diagnostic[7] = 1
                    for bad in (seed[:-1], seed + b'\0', b'\0' + seed[1:], diagnostic):
                        udp.sendto(bad, target)
                    if live:
                        print('LIVE_READY', flush=True)
                        buffered = b''
                        while not done.is_set():
                            readable, _, _ = select.select([sys.stdin.fileno()], [], [], .1)
                            if not readable:
                                continue
                            data = os.read(sys.stdin.fileno(), 1206 * 100)
                            if not data:
                                break
                            buffered += data
                            while len(buffered) >= 1206:
                                udp.sendto(buffered[:1206], target)
                                buffered = buffered[1206:]
                                received[0] += 1
                    elif packets is not None:
                        for data in packets:
                            if done.is_set():
                                break
                            udp.sendto(data, target)
                            received[0] += 1
                            time.sleep(.0008)
                    else:
                        for revolution in range(100):
                            for index in range(2):
                                if done.is_set():
                                    return
                                udp.sendto(packet(3072 + index * 192 * step, step,
                                                  100000 + revolution * 30000 + index * 1000, empty), target)
                                time.sleep(.003)
            except Exception as error:
                errors.append(str(error))

        sender = threading.Thread(target=send)
        sender.start()
        wanted = ['scan', 'pcd'] if kind == 'both' else [kind]
        count = 30 if live or packets is not None else 6
        deadline = time.monotonic() + (30 if live else 15)
        while any(len(messages[name]) < count for name in wanted):
            rclpy.spin_once(observer, timeout_sec=.03)
            assert process.poll() is None, 'driver exited during reception'
            assert not errors, errors
            assert time.monotonic() < deadline, 'insufficient ROS messages: ' + str({k: len(v) for k, v in messages.items()})
        if reliability == 'reliable':
            assert reliable_seen, 'reliable subscriber received no data'
        max_range = 0
        for output in wanted:
            for message in messages[output][:count]:
                stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
                assert started - 1 <= stamp <= time.time() + 1
                assert message.header.frame_id == 'laser'
                if output == 'scan':
                    assert len(message.ranges) == 36000 // step
                    assert len(message.intensities) == len(message.ranges)
                    assert 0 < message.scan_time <= .5
                    assert message.time_increment == 0
                    assert abs(message.angle_max - message.angle_min -
                               (len(message.ranges) - 1) * message.angle_increment) < 2e-6
                    ranges = [x for x in message.ranges if math.isfinite(x)]
                    if not live and packets is None:
                        assert math.isinf(message.ranges[0])
                        azimuth = (36000 - 3072) % 36000 if inverted else 3072
                        index = ((azimuth + step // 2) // step) % len(message.ranges)
                        assert empty or message.ranges[index] == 1.0
                else:
                    assert message.height == 1
                    assert message.row_step == message.width * message.point_step
                    assert message.point_step == 20 and len(message.data) == message.row_step
                    assert [f.name for f in message.fields] == ['x', 'y', 'z', 'intensity', 'time']
                    assert [f.offset for f in message.fields] == [0, 4, 8, 12, 16]
                    rows = list(struct.iter_unpack(('>' if message.is_bigendian else '<') + 'fffff', message.data))
                    assert len(rows) == message.width
                    assert all(z == 0 and 0 <= intensity <= 255 and 0 <= t < .5
                               for x, y, z, intensity, t in rows)
                    ranges = [math.hypot(x, y) for x, y, _, _, _ in rows]
                    if rows and not live and packets is None:
                        expected = math.radians((-(30.72 - 180) if inverted else 30.72 - 180) + offset)
                        assert abs(math.sin(math.atan2(rows[0][1], rows[0][0]) - expected)) < 1e-6
                if empty:
                    assert not ranges
                else:
                    assert ranges
                    max_range = max(max_range, max(ranges))
                    assert all(abs(r / .002 - round(r / .002)) < .02 for r in ranges)
                    if not live and packets is None:
                        assert all(abs(r - 1) < 1e-6 for r in ranges), '2 mm/code unit regression'
        result = {'kind': kind, 'step': step, 'qos': reliability, 'live': live,
                  'packets': received[0], 'messages': {k: len(v) for k, v in messages.items()},
                  'max_range_m': max_range}
        print('PASS ' + json.dumps(result), flush=True)
        return result
    except Exception:
        log.seek(0)
        print(log.read(), file=sys.stderr)
        raise
    finally:
        done.set()
        if sender:
            sender.join(2)
            assert not sender.is_alive()
        stop(process)
        for subscription in subscriptions:
            observer.destroy_subscription(subscription)
        log.close()


def startup_checks(observer, executable):
    for parameter in ('port:=0', 'sensorip:=invalid', 'range_max:=-1.0',
                      'output_type:=invalid', 'qos_reliability:=invalid', 'pcd_topic:=scan'):
        result = subprocess.run([executable, '--ros-args', '-p', parameter],
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=8)
        assert result.returncode != 0, parameter
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as reserved:
        reserved.bind(('127.0.0.1', 0))
        port = reserved.getsockname()[1]
        result = subprocess.run([executable, '--ros-args', '-p', 'hostip:=127.0.0.1',
                                 '-p', 'port:=' + str(port)], capture_output=True, timeout=8)
        assert result.returncode != 0 and b'bind' in result.stderr
    port = free_port()
    messages = []
    sub = observer.create_subscription(LaserScan, '/source_filter_test', messages.append, 10)
    process = subprocess.Popen([executable, '--ros-args', '-p', 'hostip:=127.0.0.1',
                                '-p', 'sensorip:=127.0.0.2', '-p', 'port:=' + str(port),
                                '-p', 'scan_topic:=/source_filter_test'],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        deadline = time.monotonic() + 8
        while observer.count_publishers('/source_filter_test') == 0:
            rclpy.spin_once(observer, timeout_sec=.05)
            assert process.poll() is None
            assert time.monotonic() < deadline
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
            deadline = time.monotonic() + 1.5
            n = 0
            while time.monotonic() < deadline:
                udp.sendto(packet(3072, 8, n * 30000), ('127.0.0.1', port))
                n += 1
                rclpy.spin_once(observer, timeout_sec=.02)
        assert not messages, 'wrong source IP was accepted'
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as expected:
            expected.bind(('127.0.0.2', 0))
            deadline = time.monotonic() + 5
            while not messages:
                expected.sendto(packet(3072, 8, n * 30000), ('127.0.0.1', port))
                n += 1
                rclpy.spin_once(observer, timeout_sec=.02)
                assert time.monotonic() < deadline, 'expected source IP was rejected'
    finally:
        stop(process)
        observer.destroy_subscription(sub)
    print('PASS invalid parameters, exclusive bind, source whitelist and idle shutdown', flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--node', required=True)
    parser.add_argument('--capture')
    parser.add_argument('--live-stdin', action='store_true')
    parser.add_argument('--launches', action='store_true')
    parser.add_argument('--step', type=int, default=8)
    args = parser.parse_args()
    os.environ.setdefault('ROS_DOMAIN_ID', str(100 + os.getpid() % 80))
    os.environ.setdefault('ROS_LOCALHOST_ONLY', '1')
    rclpy.init()
    observer = rclpy.create_node('lakibeam1h_test_observer')
    try:
        if args.launches:
            for kind in ('both', 'scan', 'pcd'):
                launch_file = 'lakibeam1h' + ('' if kind == 'both' else '_' + kind) + '.launch.py'
                check(observer, args.node, kind=kind, launch_file=launch_file,
                      inverted=True, offset=30)
        elif args.live_stdin:
            check(observer, args.node, step=args.step, live=True)
        elif args.capture:
            with open(args.capture, 'rb') as stream:
                data = stream.read()
            assert data and len(data) % 1206 == 0
            packets = [data[n:n + 1206] for n in range(0, len(data), 1206)]
            check(observer, args.node, step=args.step, packets=packets)
        else:
            startup_checks(observer, args.node)
            for step in (4, 8, 12, 16):
                check(observer, args.node, step=step)
            check(observer, args.node, kind='scan', reliability='best_effort', inverted=True, offset=30)
            check(observer, args.node, kind='pcd', inverted=True, offset=-30)
            check(observer, args.node, empty=True)
    finally:
        observer.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
