#!/usr/bin/python3
"""Record a bag only around the mission's port check.

Watches /task_status. Recording (scripts/record_session.sh, same topics) starts when the
mission's next stage becomes START_STAGES[0] (the move above the port box) and stops when
the port check is over, so each mission cycle gives one short bag. Runs until Ctrl-C.
"""
import argparse
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from std_msgs.msg import String

ROOT = Path(__file__).resolve().parent.parent
# Recording runs while the mission's NEXT stage is one of these: the move to the box (so the
# recorder is already running when the arm arrives) and the port check with its retries.
STAGES = ('move_fixture', 'observe_ports', 'refine_port')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-root', default=str(ROOT / 'recordings'))
    parser.add_argument('--prefix', default='port_check')
    parser.add_argument('--recorder', default=str(ROOT / 'scripts' / 'record_session.sh'),
                        help='command started as: RECORDER OUTPUT_DIRECTORY')
    args = parser.parse_args()

    rclpy.init(args=[])
    node = rclpy.create_node('record_port_check')
    state = {'next': None}

    def status(msg):
        try:
            state['next'] = json.loads(msg.data).get('next')
        except (ValueError, AttributeError):
            pass

    node.create_subscription(String, '/task_status', status, 10)
    recorder = None
    count = 0

    def stop():
        nonlocal recorder
        if recorder is None:
            return
        if recorder.poll() is None:
            os.killpg(recorder.pid, signal.SIGINT)  # rosbag finalises on SIGINT
            try:
                recorder.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(recorder.pid, signal.SIGKILL)
        print(f'Stopped recording (recorder exit code {recorder.returncode}).', flush=True)
        recorder = None

    print('Waiting for the mission to move to the port box (Ctrl-C to quit).', flush=True)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            wanted = state['next'] in STAGES
            if recorder is not None and recorder.poll() is not None:
                # The recorder ended by itself (missing camera streams, disk, ...).
                print(f'Recorder exited early with code {recorder.returncode}.', flush=True)
                recorder = None
                while rclpy.ok() and state['next'] in STAGES:  # not again in this cycle
                    rclpy.spin_once(node, timeout_sec=0.1)
                continue
            if wanted and recorder is None:
                count += 1
                output = Path(args.output_root) / f"{args.prefix}_{time.strftime('%Y%m%d_%H%M%S')}"
                print(f'Port check coming up: recording to {output}', flush=True)
                recorder = subprocess.Popen([args.recorder, str(output)], start_new_session=True)
            elif not wanted and recorder is not None:
                stop()
    except KeyboardInterrupt:
        pass
    finally:
        stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    print(f'{count} recording(s) started.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
