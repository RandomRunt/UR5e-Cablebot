"""ROS integration test. Launches only mock nodes in a separate DDS domain."""
import os
import signal
import subprocess
import tempfile
import time
import unittest

os.environ['ROS_DOMAIN_ID']='87'
os.environ['ROS_LOCALHOST_ONLY']='1'
os.environ['ROS_LOG_DIR']='/tmp/cablebot-integration-logs'
import rclpy
from rcl_interfaces.srv import SetParameters
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
from rclpy.action import ActionClient
from std_srvs.srv import Trigger
from control_msgs.action import GripperCommand
from cablebot_interfaces.action import ExecuteTask

class MockMission(unittest.TestCase):
    mission_args=[]

    @classmethod
    def setUpClass(cls):
        cls.logs=[]; cls.processes=[]
        for package, executable, args in [
            ('cablebot_mission','mission_controller',['--ros-args','-p','pickup_orientation_calibrated:=true',*cls.mission_args]),
            ('cablebot_bringup','mock_backend',[]),
            ('cablebot_gripper','gripper_controller',['--ros-args','-p','mode:=mock'])]:
            log=tempfile.TemporaryFile(mode='w+')
            cls.logs.append(log)
            cls.processes.append(subprocess.Popen(['ros2','run',package,executable,*args],
                                                   stdout=log,stderr=log,start_new_session=True))
        rclpy.init();cls.node=rclpy.create_node('pickup_integration_test')
        cls.next=cls.node.create_client(Trigger,'/mission/next')
        assert cls.next.wait_for_service(timeout_sec=15),'Mission did not start'
        time.sleep(0.5)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node();rclpy.shutdown()
        for proc in cls.processes:
            os.killpg(proc.pid,signal.SIGINT)
        for proc,log in zip(cls.processes,cls.logs):
            try: proc.wait(timeout=8)
            except subprocess.TimeoutExpired: os.killpg(proc.pid,signal.SIGKILL);proc.wait()
            log.seek(0);print(log.read());log.close()

    def wait(self,future,timeout=10):
        rclpy.spin_until_future_complete(self.node,future,timeout_sec=timeout)
        self.assertTrue(future.done(),'ROS future timed out')
        return future.result()

    def trigger(self,name):
        client=self.node.create_client(Trigger,name)
        self.assertTrue(client.wait_for_service(timeout_sec=3))
        return self.wait(client.call_async(Trigger.Request()))

    def parameter(self,node,name,value):
        client=self.node.create_client(SetParameters,f'/{node}/set_parameters')
        self.assertTrue(client.wait_for_service(timeout_sec=3))
        if isinstance(value,bool): val=ParameterValue(type=ParameterType.PARAMETER_BOOL,bool_value=value)
        elif isinstance(value,int): val=ParameterValue(type=ParameterType.PARAMETER_INTEGER,integer_value=value)
        else: val=ParameterValue(type=ParameterType.PARAMETER_DOUBLE,double_value=value)
        request=SetParameters.Request(parameters=[Parameter(name=name,value=val)])
        self.assertTrue(self.wait(client.call_async(request)).results[0].successful)

    def test_steps_full_run_failure_and_cancel(self):
        from cablebot_mission.sequence import STEPS
        expected=list(STEPS)
        for stage in expected:
            result=self.trigger('/mission/next')
            self.assertTrue(result.success,result.message)
            self.assertIn(stage+' succeeded',result.message)
        self.assertIn('complete',self.trigger('/mission/next').message)
        # Independent gripper check after mission completion.
        grip=ActionClient(self.node,GripperCommand,'/gripper_command')
        self.assertTrue(grip.wait_for_server(timeout_sec=3))
        goal=GripperCommand.Goal();goal.command.position=0.04
        handle=self.wait(grip.send_goal_async(goal));self.assertTrue(handle.accepted)
        reply=self.wait(handle.get_result_async())
        self.assertEqual(reply.status,4);self.assertTrue(reply.result.reached_goal)
        # Full-run action uses the same stage implementation.
        self.assertTrue(self.trigger('/mission/reset').success)
        run=ActionClient(self.node,ExecuteTask,'/execute_task')
        self.assertTrue(run.wait_for_server(timeout_sec=3))
        handle=self.wait(run.send_goal_async(ExecuteTask.Goal()))
        reply=self.wait(handle.get_result_async())
        self.assertEqual(reply.status,4);self.assertTrue(reply.result.success,reply.result.reason)
        # Eleven /motion/move calls per cycle, two cycles; fail the next move
        # (move_cable, straight after home).
        self.parameter('mock_backend','failure_on_move',23)
        self.assertTrue(self.trigger('/mission/reset').success)
        self.assertIn('home succeeded',self.trigger('/mission/next').message)
        failed=self.trigger('/mission/next')
        self.assertFalse(failed.success)
        self.assertIn('MOCK failure',failed.message)
        self.assertFalse(self.trigger('/mission/next').success)
        # Missing observations and cancellation must not advance into a move.
        self.parameter('mock_backend','publish_observations',False)
        self.parameter('mission_controller','max_observation_age',0.05)
        time.sleep(0.2)
        self.assertTrue(self.trigger('/mission/reset').success)
        handle=self.wait(run.send_goal_async(ExecuteTask.Goal()))
        time.sleep(0.2)
        self.assertTrue(self.wait(handle.cancel_goal_async()).goals_canceling)
        reply=self.wait(handle.get_result_async())
        self.assertEqual(reply.status,5);self.assertFalse(reply.result.success)
        self.assertTrue(self.trigger('/mission/reset').success)
        self.parameter('mission_controller','observation_timeout',0.2)
        self.assertTrue(self.trigger('/mission/next').success)  # home
        self.assertTrue(self.trigger('/mission/next').success)  # move_cable
        missing=self.trigger('/mission/next')
        self.assertFalse(missing.success)
        self.assertIn('No fresh',missing.message)

class ServiceMission(MockMission):
    """Repeats the mission scenarios through /gripper/control and telemetry."""
    mission_args=['-p','gripper_interface:=service']

    def test_invalid_interface_rejected(self):
        result=subprocess.run(['ros2','run','cablebot_mission','mission_controller',
            '--ros-args','-p','gripper_interface:=bad'],capture_output=True,text=True,timeout=10)
        self.assertNotEqual(result.returncode,0)
        self.assertIn('gripper_interface must be',result.stderr)

class DemoConnectorMission(MockMission):
    """Fixed demo connector: no observation is needed at observe_depth."""
    mission_args=['-p','gripper_interface:=service','-p','connector_source:=demo']

    def test_steps_full_run_failure_and_cancel(self):
        from cablebot_mission.sequence import STEPS
        self.parameter('mock_backend','publish_observations',False)
        for stage in STEPS:
            result=self.trigger('/mission/next')
            self.assertTrue(result.success,result.message)
            self.assertIn(stage+' succeeded',result.message)

if __name__=='__main__': unittest.main()
