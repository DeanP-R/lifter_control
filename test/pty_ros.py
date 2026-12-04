#!/usr/bin/env python3
"""Run the installed bridge and a DDS client against virtual Protocol 2 firmware."""
import argparse
from collections import deque
from contextlib import contextmanager
import os
from pathlib import Path
import signal
import subprocess
from time import monotonic

import rclpy
from rclpy.node import Node
from ament_index_python.packages import get_package_prefix
from lifter_interfaces.msg import Event, Telemetry
from lifter_interfaces.srv import SupervisedCommand, Supervision


@contextmanager
def process(command, **options):
    child = subprocess.Popen(command, **options)
    try:
        yield child
    finally:
        child.send_signal(signal.SIGINT)
        child.wait(timeout=5)


def exercise(binary, production, osir_launch):
    with process([binary, '1'], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                 text=True) as plant:
        port = plant.stdout.readline().strip()
        assert port.startswith('/dev/pts/'), port

        def control(command):
            print(command, file=plant.stdin, flush=True)
            response = plant.stdout.readline()
            assert response.startswith('plant '), response

        bridge = Path(get_package_prefix('lifter_comms')) / 'lib/lifter_comms/lead_screw_node.py'
        command_line = (['ros2', 'launch', 'state_estimation', 'lead_screw_commissioning.launch.py',
                         f'port:={port}'] if osir_launch else
                        [str(bridge), '--ros-args', '-p', f'port:={port}', '-p', 'boot_delay:=0.2'])
        with process(command_line):
            node = Node('lifter_pty_test')
            events, samples = deque(maxlen=128), deque(maxlen=50)
            node.create_subscription(Event, 'lifter/events', events.append, 50)
            node.create_subscription(Telemetry, 'lifter/telemetry', samples.append, 20)
            gateway = node.create_client(SupervisedCommand, 'lifter/supervised_command')
            supervision = node.create_client(Supervision, 'lifter/supervision')
            session = challenge = ''
            renew_at = 0.

            def lease(operation, expect_revocation=False):
                nonlocal session, challenge, renew_at
                future = supervision.call_async(Supervision.Request(
                    operation=operation, session=session, challenge=challenge))
                rclpy.spin_until_future_complete(node, future, timeout_sec=.4)
                assert future.done()
                reply = future.result()
                if expect_revocation and not reply.accepted:
                    assert reply.message == 'Invalid, stale or expired renewal', reply
                    session = challenge = ''
                    return
                assert reply.accepted, reply
                session, challenge = reply.session, reply.challenge
                renew_at = monotonic() + .15

            def wait(check, seconds=3, expect_revocation=False):
                deadline = monotonic() + seconds
                while monotonic() < deadline:
                    if result := check():
                        return result
                    if session and monotonic() >= renew_at:
                        lease(2, expect_revocation)
                    rclpy.spin_once(node, timeout_sec=.02)
                raise AssertionError(f'Timeout; events {[(e.code,e.sequence,e.flags) for e in events]}')

            def command(code, value=0, candidate=0, queued=True):
                events.clear()
                # The bridge allows one transaction. Wait for a keepalive to clear if needed.
                def attempt():
                    reply = gateway.call_async(SupervisedCommand.Request(session=session, command=code, value=value,
                                                               candidate_sequence=candidate))
                    rclpy.spin_until_future_complete(node, reply, timeout_sec=1)
                    assert reply.done()
                    result = reply.result()
                    return None if result.message in ('Request in progress', 'Bridge unavailable or command unsupported', 'CLEAR requires confirmed drive-off Fault state') else result

                reply = wait(attempt)
                assert reply.queued == queued, reply
                return reply.sequence

            def event(code, sequence=None, seconds=3):
                return wait(lambda: next((e for e in events if e.code == code and
                                          (sequence is None or e.sequence == sequence)), None),
                            seconds, expect_revocation=code == 0x85)

            try:
                assert gateway.wait_for_service(timeout_sec=5)
                wait(lambda: samples and samples[-1].distance_fresh, 6)
                lease(1)
                if not production:
                    control('position -7490')
                    control('pace .75')
                started = monotonic()
                sequence = command(1)
                event(0x89, sequence, 17)
                if not production:
                    assert monotonic() - started > 10
                    control('pace 1')
                wait(lambda: samples and samples[-1].state == 6 and not samples[-1].homed)
                command(17, candidate=(sequence + 1) % 256, queued=False)
                command(17, candidate=sequence)
                assert event(0x83, sequence).value == 0
                wait(lambda: samples and samples[-1].homed)
                if production:
                    assert event(0x81, command(3, -180)).flags == 7
                    assert event(0x81, command(4)).flags == 7
                else:
                    started = monotonic()
                    moved = command(3, -180)
                    assert abs(event(0x84, moved).value + 180) <= 30
                    assert monotonic() - started >= .15
                    wait(lambda: samples and samples[-1].state == 0)
                    assert abs(samples[-1].encoder_mm - samples[-1].encoder_counts / 100) < .001
                    control('surface 16')
                    wait(lambda: samples and samples[-1].distance_mm >= 13)
                    tracked = command(4)
                    event(0x80, tracked)
                    wait(lambda: samples and samples[-1].state == 3 and
                         abs(samples[-1].distance_mm - 10) <= 3, 8)
                    held = command(5)
                    event(0x80, held)
                    control('stall 1')
                    stalled = command(3, -400)
                    assert event(0x85, stalled).flags == 0x20
                    session = ''
                    event(0x80, command(8))
                    wait(lambda: samples and samples[-1].state == 0 and not samples[-1].homed)
                sequence = command(6)
                session = ''
                event(0xe2, sequence)
            finally:
                node.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('production_plant')
    parser.add_argument('tracking_plant')
    parser.add_argument('--osir-launch', action='store_true')
    args = parser.parse_args()
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
    rclpy.init()
    try:
        exercise(args.production_plant, True, args.osir_launch)
        exercise(args.tracking_plant, False, args.osir_launch)
        print('ROS 2 DDS client → installed bridge → PTY → firmware passed')
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
