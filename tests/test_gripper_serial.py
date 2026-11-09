"""Exercise the real serial host path against a pseudo-terminal, not a Teensy."""
import json
import math
import os
import select
import signal
import subprocess
import tempfile
import threading
import time
import tty
import unittest

os.environ['ROS_DOMAIN_ID']='88'
os.environ['ROS_LOCALHOST_ONLY']='1'
os.environ['ROS_LOG_DIR']='/tmp/cablebot-serial-test-logs'
import rclpy
from rclpy.action import ActionClient
from control_msgs.action import GripperCommand
from cablebot_interfaces.msg import GripperTelemetry
from cablebot_interfaces.srv import GripperControl
from std_srvs.srv import Trigger
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
from rcl_interfaces.srv import SetParameters

class SerialGripper(unittest.TestCase):
    def test_serial_reply_and_timeout(self):
        self.exercise_serial(True)

    def test_open_loop_without_sensor(self):
        self.exercise_serial(False)

    def test_incompatible_contact_configuration_rejected(self):
        result=subprocess.run(['ros2','run','cablebot_gripper','gripper_controller',
            '--ros-args','-p','mode:=serial','-p','use_fsr:=false',
            '-p','require_force_contact:=true','-p','serial_device:=/nonexistent/calibration-test'],
            capture_output=True,text=True,timeout=10)
        self.assertNotEqual(result.returncode,0)
        self.assertIn('require_force_contact needs use_fsr=true',result.stderr)

    def exercise_serial(self, use_fsr):
        master,slave=os.openpty()
        tty.setraw(slave)
        device=os.ttyname(slave)
        stop=threading.Event();commands=[];respond=threading.Event();respond.set()
        streaming=threading.Event();streaming.set()
        completed=threading.Event();completed.set()
        open_loop=threading.Event()
        if not use_fsr: open_loop.set()
        contact_mode=['detected' if use_fsr else 'legacy']
        contact_observation=[False, 0]
        def device_loop():
            buffer=b''
            while not stop.is_set():
                if streaming.is_set():
                    telemetry=dict(event='telemetry', mcu_time_ms=123, valid=True,
                                   sensor_mode_selected=True, fsr_enabled=True,
                                   actuator_enabled=False, fault=False,
                                   force_raw_adc=700, force_voltage_v=0.564, commanded_pulse_us=1500,
                                   detail='PTY synthetic FSR data')
                    telemetry.update(contact_checked=contact_observation[0],
                                     force_contact_detected=contact_observation[0],
                                     contact_command_id=contact_observation[1])
                    if open_loop.is_set():
                        telemetry.update(valid=False,
                                         force_raw_adc=0, force_voltage_v=None,
                                         detail='OPEN LOOP: FSR disabled; synthetic PTY',
                                         contact_checked=False, force_contact_detected=False,
                                         contact_command_id=0, fsr_enabled=False)
                    os.write(master,(json.dumps(telemetry)+'\n').encode())
                if not select.select([master],[],[],0.05)[0]: continue
                try: buffer+=os.read(master,4096)
                except OSError: return
                while b'\n' in buffer:
                    line,buffer=buffer.split(b'\n',1)
                    try: command=json.loads(line)
                    except ValueError: continue
                    commands.append(command)
                    if command['cmd']=='SET_SENSOR_MODE':
                        reply=dict(id=command['id'], ok=True, completed=True,
                                   sensor_mode_selected=True, fsr_enabled=command['use_fsr'])
                        os.write(master,(json.dumps(reply)+'\n').encode())
                        continue
                    if command['cmd'] in ('OPEN', 'CLOSE', 'HOME', 'REARM'):
                        reply=dict(id=command['id'], ok=True, completed=completed.is_set(),
                                   reason='Synthetic command window complete; grip unmeasured')
                        contact_observation[:]=[False, 0]
                        if command['cmd']=='CLOSE' and contact_mode[0]!='legacy':
                            detected=contact_mode[0] in ('detected','invalid')
                            reply.update(contact_checked=contact_mode[0]!='invalid',
                                         force_contact_detected=detected)
                            contact_observation[:]=[contact_mode[0]=='detected', command['id']]
                            if contact_mode[0]=='missing':
                                reply.update(ok=False,error='No sustained force contact')
                        os.write(master,(json.dumps(reply)+'\n').encode())
                        continue
                    if command['cmd']!='MOVE' or not respond.is_set(): continue
                    # A stale unrelated reply must be ignored.
                    wrong=dict(id=command['id']+100,ok=True,width=0.04,object=False)
                    obj=command['width']<0.015
                    reply=dict(id=command['id'],ok=True,width=max(command['width'],0.015),object=obj)
                    os.write(master,(json.dumps(wrong)+'\n'+json.dumps(reply)+'\n').encode())
        thread=threading.Thread(target=device_loop);thread.start()
        log=tempfile.TemporaryFile(mode='w+')
        proc=subprocess.Popen(['ros2','run','cablebot_gripper','gripper_controller','--ros-args',
                               '-p','mode:=serial','-p',f'serial_device:={device}','-p','timeout:=0.3','-p','command_enabled:=true',
                               '-p','telemetry_timeout:=0.2','-p','open_angle_deg:=145.0',
                               '-p','close_angle_deg:=35.0','-p',f'require_force_contact:={str(use_fsr).lower()}',
                               '-p',f'use_fsr:={str(use_fsr).lower()}'],
                              stdout=log,stderr=log,start_new_session=True)
        rclpy.init();node=rclpy.create_node('serial_gripper_test')
        samples=[]
        subscription=node.create_subscription(GripperTelemetry,'/gripper/telemetry',samples.append,10)
        control=node.create_client(GripperControl,'/gripper/control')
        rearm=node.create_client(Trigger,'/gripper/rearm')
        client=ActionClient(node,GripperCommand,'/gripper_command')
        def wait(future):
            rclpy.spin_until_future_complete(node,future,timeout_sec=5)
            self.assertTrue(future.done());return future.result()
        def grip(width):
            goal=GripperCommand.Goal();goal.command.position=width
            handle=wait(client.send_goal_async(goal));self.assertTrue(handle.accepted)
            return wait(handle.get_result_async())
        try:
            self.assertTrue(client.wait_for_server(timeout_sec=10))
            self.assertTrue(control.wait_for_service(timeout_sec=3))
            end=time.monotonic()+2
            while not samples and time.monotonic()<end:
                rclpy.spin_once(node,timeout_sec=0.05)
            self.assertTrue(any(msg.sensor_mode_selected and msg.fsr_enabled == use_fsr
                                and not msg.fault for msg in samples))
            if use_fsr:
                self.assertTrue(any(msg.valid and msg.force_raw_adc==700 for msg in samples))
            else:
                self.assertTrue(any(not msg.valid and math.isnan(msg.force_voltage_v) for msg in samples))
            self.assertEqual(commands[0]['cmd'],'SET_SENSOR_MODE')
            self.assertIs(commands[0]['use_fsr'], use_fsr)
            params=node.create_client(SetParameters,'/gripper_controller/set_parameters')
            self.assertTrue(params.wait_for_service(timeout_sec=2))
            changed=wait(params.call_async(SetParameters.Request(parameters=[Parameter(
                name='use_fsr', value=ParameterValue(type=ParameterType.PARAMETER_BOOL,
                                                       bool_value=not use_fsr))])))
            self.assertFalse(changed.results[0].successful) # Restart-only, no silent live changes.
            self.assertTrue(wait(rearm.call_async(Trigger.Request())).success)
            # High-level commands complete independently of width/grip actions.
            for command in ('OPEN','CLOSE','HOME'):
                reply=wait(control.call_async(GripperControl.Request(command=command)))
                self.assertTrue(reply.success,reply.reason)
                packet = next(c for c in reversed(commands) if c['cmd'] == command)
                if command == 'HOME':
                    self.assertNotIn('angle_deg', packet)
                else:
                    self.assertEqual(packet['angle_deg'], 145.0 if command == 'OPEN' else 35.0)
                if command == 'CLOSE' and use_fsr:
                    self.assertTrue(packet['require_contact'])
                    self.assertTrue(reply.contact_checked)
                    self.assertTrue(reply.force_contact_detected)
                else:
                    self.assertFalse(reply.force_contact_detected)
            if use_fsr:
                self.assertTrue(wait(control.call_async(GripperControl.Request(command='CLOSE'))).success)
                end=time.monotonic()+2
                while not any(msg.force_contact_detected for msg in samples) and time.monotonic()<end:
                    rclpy.spin_once(node,timeout_sec=0.05)
                self.assertTrue(any(msg.contact_checked and msg.force_contact_detected
                                    and msg.contact_command_id>0 for msg in samples))
                for mode in ('missing','legacy','invalid'):
                    contact_mode[0]=mode
                    reply=wait(control.call_async(GripperControl.Request(command='CLOSE')))
                    self.assertFalse(reply.success,mode)
                contact_mode[0]='detected'
            self.assertFalse(wait(control.call_async(GripperControl.Request(command='INVALID'))).success)
            completed.clear()
            self.assertFalse(wait(control.call_async(GripperControl.Request(command='CLOSE'))).success)
            completed.set()
            self.assertTrue(rearm.wait_for_service(timeout_sec=2))
            self.assertTrue(wait(rearm.call_async(Trigger.Request())).success)
            opened=grip(0.04);self.assertEqual(opened.status,4);self.assertTrue(opened.result.reached_goal)
            closed=grip(0.0);self.assertEqual(closed.status,4);self.assertTrue(closed.result.stalled)
            respond.clear()
            failure=grip(0.04);self.assertEqual(failure.status,6)
            end=time.monotonic()+1
            while time.monotonic()<end and not any(c['cmd']=='STOP' for c in commands): time.sleep(0.02)
            self.assertTrue(any(c['cmd']=='STOP' for c in commands))
            # Cancellation also sends STOP, without waiting for host timeout.
            goal=GripperCommand.Goal();goal.command.position=0.02
            handle=wait(client.send_goal_async(goal));self.assertTrue(handle.accepted)
            wait(handle.cancel_goal_async())
            self.assertEqual(wait(handle.get_result_async()).status,5)
            # Missing electrical readings do not prevent high-level open-loop commands.
            respond.set();samples.clear()
            if use_fsr: open_loop.set()
            else: open_loop.clear()
            end=time.monotonic()+2
            while not any('differs' in msg.detail for msg in samples) and time.monotonic()<end:
                rclpy.spin_once(node,timeout_sec=0.05)
            self.assertTrue(any(not msg.valid and msg.fault and 'differs' in msg.detail
                                for msg in samples))
            self.assertFalse(wait(control.call_async(GripperControl.Request(command='OPEN'))).success)
            streaming.clear()
            samples.clear()
            end=time.monotonic()+2
            while not any(msg.fault and not msg.valid for msg in samples) and time.monotonic()<end:
                rclpy.spin_once(node,timeout_sec=0.05)
            self.assertTrue(any(msg.fault and not msg.valid and 'stale' in msg.detail for msg in samples))
        finally:
            node.destroy_node();rclpy.shutdown()
            os.killpg(proc.pid,signal.SIGINT)
            try: proc.wait(timeout=5)
            except subprocess.TimeoutExpired: os.killpg(proc.pid,signal.SIGKILL);proc.wait()
            stop.set();thread.join();os.close(master);os.close(slave)
            log.seek(0);print(log.read());log.close()

if __name__=='__main__':unittest.main()
