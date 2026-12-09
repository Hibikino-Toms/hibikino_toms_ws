"""ROS checks for the recording script's explicitly requested recovery."""

import argparse
import json
import os
from pathlib import Path
import signal
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import String
from std_srvs.srv import Trigger


def call_trigger(node, service, timeout):
    client = node.create_client(Trigger, service)
    if not client.wait_for_service(timeout_sec=timeout):
        return None
    future = client.call_async(Trigger.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    return future.result() if future.done() else None


def stop_owner(node, pid, start_ticks):
    try:
        fd = os.pidfd_open(pid)
    except ProcessLookupError:
        return True  # The recording script already exited.
    try:
        try:
            stat = Path(f'/proc/{pid}/stat').read_text()
        except FileNotFoundError:
            return True
        if stat.rsplit(') ', 1)[1].split()[19] != start_ticks:
            print('The saved recording process has changed. Recovery did not signal it.')
            return False
        if node.count_publishers('/patrol/state') <= 1:
            response = call_trigger(node, '/patrol/stop', 2.0)
            if response is not None:
                print(f'Patrol stop: {response.message}', flush=True)
        print('Stopping the managed launch and finalizing the previous recording.', flush=True)
        signal.pidfd_send_signal(fd, signal.SIGTERM)
        return True
    except ProcessLookupError:
        return True
    finally:
        os.close(fd)


def check_idle(node):
    """Avoid starting hardware alongside a stack launched outside our script."""
    deadline = time.monotonic() + 6.0
    empty_since = time.monotonic()
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        now = time.monotonic()
        names = set(node.get_node_names())
        if (names & {'patrol_supervisor', 'arm_xy_tracker', 'ee_grab',
                     'vision_service_realtime', 'grab_harvest'}
                or node.count_publishers('/patrol/state')):
            empty_since = now
        elif now - empty_since >= 1.0:
            return True
    print('An existing harvest stack is still visible. Shut down its launch before recovering.', flush=True)
    return False


def wait_ready(node, resume):
    current = None

    def receive(message):
        nonlocal current
        try:
            status = json.loads(message.data)
            age = node.get_clock().now().nanoseconds / 1e9 - float(status['stamp'])
            if -0.05 <= age <= 0.6:
                current = status
        except (KeyError, TypeError, ValueError):
            return

    node.create_subscription(String, '/patrol/state', receive, 1)
    deadline = time.monotonic() + 240.0
    previous = None
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
        if current is None:
            continue
        status, current = current, None
        state = status.get('state')
        blockers = tuple(status.get('preparation_blockers') or ())
        if (state, blockers) != previous:
            detail = ', '.join(blockers) or status.get('reason', '')
            print(f'Patrol recovery: {state} {detail}', flush=True)
            previous = (state, blockers)
        if state in {'FAULT', 'STOPPED', 'RECOVERY_REQUIRED'}:
            return False
        if state == 'READY_TO_START' and status.get('start_ready') is True:
            if not resume:
                return True
            if node.count_publishers('/patrol/state') != 1:
                print('Recovery could not verify one patrol supervisor. Start withheld.', flush=True)
                return False
            response = call_trigger(node, '/patrol/start', 2.0)
            if response is None or not response.success:
                detail = 'service timed out' if response is None else response.message
                print(f'Patrol start was not confirmed: {detail}', flush=True)
                return False
            print(f'Patrol resumed: {response.message}', flush=True)
            return True
    print('Recovery did not reach READY_TO_START within 240 seconds. Inspect /patrol/state.', flush=True)
    return False


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    subcommands = parser.add_subparsers(dest='command', required=True)
    stop = subcommands.add_parser('stop-owner')
    stop.add_argument('pid', type=int)
    stop.add_argument('start_ticks')
    subcommands.add_parser('check-idle')
    ready = subcommands.add_parser('wait-ready')
    ready.add_argument('resume', choices=('true', 'false'))
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node('grab_recovery_' + str(os.getpid()))
    try:
        if args.command == 'stop-owner':
            success = stop_owner(node, args.pid, args.start_ticks)
        elif args.command == 'check-idle':
            success = check_idle(node)
        else:
            success = wait_ready(node, args.resume == 'true')
        return 0 if success else 1
    except (ExternalShutdownException, KeyboardInterrupt, OSError) as error:
        if isinstance(error, OSError):
            print(f'Harvest recovery: {error}', flush=True)
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
