"""Starts and stops the robot session for the browser dashboard.

/launcher/start (StartSession): mode sim = `cablebot.sh sim-mission`; mode real = the
same launch real-run uses (config/local/bringup.yaml, execution enabled, velocity 0.1
by default), only after every real-run pre-flight check passes. Starting does not move
the arm; it moves only when a mission stage is run from the page.
/launcher/stop: /motion/stop and /mission/stop, then Ctrl-C to the session (kill after
stop_timeout). /launcher/check_real runs the checks only. /launcher/status (JSON, 1 Hz).
One session at a time; refused while a mission started elsewhere is running.
"""
import json
import os
import signal
import subprocess
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger
from cablebot_interfaces.srv import StartSession

from .session_checks import real_checks, session_command

LOG_TAIL_LINES = 15


class LaunchManager(Node):
    def __init__(self):
        super().__init__('launch_manager')
        self.declare_parameter('root', os.environ.get('CABLEBOT_ROOT', ''))
        self.declare_parameter('display', ':99')
        self.declare_parameter('real_config', '')  # '' = <root>/config/local/bringup.yaml
        self.declare_parameter('stop_timeout', 8.0)
        self.declare_parameter('session_rviz', False)  # true = sessions start RViz (web.launch rviz_view:=true)
        # true = sessions open the normal RViz window on this desktop (web.launch desktop_rviz).
        self.declare_parameter('desktop_rviz', True)
        self.root = self.get_parameter('root').value
        if not self.root or not os.path.isfile(os.path.join(self.root, 'scripts', 'cablebot.sh')):
            raise RuntimeError('Repository root unknown: start through scripts/cablebot.sh web '
                               '(or pass -p root:=/path/to/MTRN4231-A-3-Cablebot)')
        self.lock = threading.Lock()
        self.process = None
        self.session = {}
        self.checks = []
        self.group = ReentrantCallbackGroup()
        self.status_pub = self.create_publisher(String, '/launcher/status', 10)
        self.motion_stop = self.create_client(Trigger, '/motion/stop', callback_group=self.group)
        self.mission_stop = self.create_client(Trigger, '/mission/stop', callback_group=self.group)
        self.create_service(StartSession, '/launcher/start', self.start, callback_group=self.group)
        self.create_service(Trigger, '/launcher/stop', self.stop, callback_group=self.group)
        self.create_service(Trigger, '/launcher/check_real', self.check_real, callback_group=self.group)
        self.create_timer(1.0, self.publish_status, callback_group=self.group)
        self.get_logger().info(f'Session launcher ready (repository {self.root})')

    def real_config(self):
        return self.get_parameter('real_config').value or os.path.join(self.root, 'config', 'local', 'bringup.yaml')

    def running(self):
        return self.process is not None and self.process.poll() is None

    def run_checks(self):
        self.checks = [dict(name=n, ok=ok, detail=d) for n, ok, d in real_checks(self.real_config())]
        return all(c['ok'] for c in self.checks)

    def check_real(self, request, response):
        response.success = self.run_checks()
        response.message = '; '.join(f"{c['name']}: {c['detail']}" for c in self.checks if not c['ok']) \
            or 'All real-robot checks pass'
        self.publish_status()
        return response

    def start(self, request, response):
        with self.lock:
            if self.running():
                response.message = f"A {self.session['mode']} session is already running; stop it first"
                return response
            names = {name for name, _ in self.get_service_names_and_types()}
            if '/mission/next' in names:
                response.message = 'A mission is already running in this ROS domain (started from a terminal?); stop it first'
                return response
            mode = request.mode.strip().lower()
            try:
                if mode == 'real' and not self.run_checks():
                    response.message = 'Real-robot checks failed: ' + '; '.join(
                        f"{c['name']}: {c['detail']}" for c in self.checks if not c['ok'])
                    return response
                command = session_command(self.root, mode, self.real_config(), request.velocity_scale)
            except ValueError as ex:
                response.message = str(ex)
                return response
            env = dict(os.environ)
            display = self.get_parameter('display').value
            virtual = os.path.exists('/tmp/.X11-unix/X' + display.lstrip(':').split('.')[0])
            if self.get_parameter('session_rviz').value and virtual:
                # RViz in the browser: on the dashboard's virtual display, software-rendered,
                # so the lighter RViz config (no image panels, 10 fps).
                env['DISPLAY'] = display
                light = os.path.join(self.root, 'src', 'cablebot_bringup', 'config', 'cablebot_dashboard.rviz')
                if os.path.isfile(light):
                    env['CABLEBOT_RVIZ_CONFIG'] = light
            elif self.get_parameter('desktop_rviz').value and (env.get('DISPLAY') or env.get('WAYLAND_DISPLAY')):
                # The RViz application in its own window on this desktop, beside the page. The
                # lighter config (no camera image panels, 10 fps): the page shows the cameras, and
                # a full RViz beside YOLO and the dashboard overloads this PC (stale detections).
                command.insert(2, 'launch_rviz:=true')
                light = os.path.join(self.root, 'src', 'cablebot_bringup', 'config', 'cablebot_dashboard.rviz')
                if os.path.isfile(light):
                    env['CABLEBOT_RVIZ_CONFIG'] = light
            elif not self.get_parameter('session_rviz').value:
                # No RViz at all: the page's workspace map only.
                command.insert(2, 'launch_rviz:=false')
            os.makedirs(os.path.join(self.root, 'log'), exist_ok=True)
            log = os.path.join(self.root, 'log', time.strftime(f'{mode}_session_%Y%m%d_%H%M%S.log'))
            with open(log, 'w') as stream:
                self.process = subprocess.Popen(command, cwd=self.root, env=env, stdout=stream,
                                                stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                                start_new_session=True)
            self.session = dict(mode=mode, started=time.time(), log=log, command=' '.join(command),
                                velocity_scale=float(command[-1].split(':=')[1]) if mode == 'real' else None,
                                display=env.get('DISPLAY', ''))
            self.get_logger().info(f'Started {mode} session (pid {self.process.pid}): {log}')
            response.success = True
            response.message = f'{mode} session started; log {log}'
        self.publish_status()
        return response

    def stop(self, request, response):
        if not self.running():
            response.message = 'No session running from the dashboard'
            return response
        for client in (self.motion_stop, self.mission_stop):
            if client.service_is_ready():
                future = client.call_async(Trigger.Request())
                end = time.monotonic() + 3.0
                while not future.done() and time.monotonic() < end:
                    time.sleep(0.05)
        response.success = self.terminate()
        response.message = 'Session stopped' if response.success else 'Session did not stop; killed'
        self.publish_status()
        return response

    def terminate(self):
        """Ctrl-C to the whole session, as on a terminal; kill after stop_timeout."""
        process = self.process
        if process is None or process.poll() is not None:
            return True
        try:
            os.killpg(process.pid, signal.SIGINT)
        except ProcessLookupError:
            return True
        try:
            process.wait(timeout=float(self.get_parameter('stop_timeout').value))
            return True
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=5)
            return False

    def log_tail(self):
        path = self.session.get('log')
        if not path or not os.path.exists(path):
            return []
        with open(path, 'rb') as stream:
            stream.seek(0, os.SEEK_END)
            stream.seek(max(0, stream.tell() - 16384))
            lines = stream.read().decode(errors='replace').splitlines()
        return lines[-LOG_TAIL_LINES:]

    def publish_status(self):
        running = self.running()
        exit_code = None if self.process is None or running else self.process.returncode
        status = dict(self.session, running=running, exit_code=exit_code,
                      pid=self.process.pid if running else None, checks=self.checks,
                      real_config=self.real_config(), log_tail=self.log_tail())
        if not self.session:
            status['mode'] = None
        self.status_pub.publish(String(data=json.dumps(status)))


def main(args=None):
    rclpy.init(args=args)
    node = LaunchManager()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Stopping the dashboard also stops the session it started.
        node.terminate()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
