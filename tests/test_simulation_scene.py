"""Description and simulation scene contracts; no robot/network connections."""
import copy
import importlib.util
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET
import yaml
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch_ros.utilities import evaluate_parameters

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src/cablebot_bringup'))
from cablebot_bringup.simulation_scene import scene_from_config


class SimulationSceneTest(unittest.TestCase):
    def setUp(self):
        self.share = Path(get_package_share_directory('cablebot_description'))
        self.config = yaml.safe_load((self.share/'config/simulation_scene.yaml').read_text())

    def model(self, stub=False):
        name = 'cablebot_sim_stub.urdf.xacro' if stub else 'cablebot_sim.urdf.xacro'
        return ET.fromstring(xacro.process_file(str(self.share/'urdf'/name),
            mappings={'name':'ur','ur_type':'ur5e','use_fake_hardware':'true','safety_limits':'true'}).toxml())

    def test_reference_safety_boxes_and_table(self):
        scene = scene_from_config(self.config)
        self.assertTrue(scene.is_diff)
        self.assertTrue(scene.robot_state.is_diff)
        actual = {o.id:o for o in scene.world.collision_objects}
        expected = {'backWall':([2.4,.04,1.],[.85,-.25,.5]),
                    'sideWall':([.04,1.2,1.],[-.3,.25,.5]),
                    'frontWall':([1.5,.04,1.],[.48,.70,.36]),
                    'ceiling':([1.5,1.,.04],[.5,.25,1.1])}
        self.assertEqual(set(actual),set(expected)|{'table'})
        for name,(size,xyz) in expected.items():
            obj=actual[name]
            self.assertEqual(obj.header.frame_id,'world')
            self.assertEqual(list(obj.primitives[0].dimensions),size)
            pose=obj.primitive_poses[0]
            self.assertEqual([pose.position.x,pose.position.y,pose.position.z],xyz)
            self.assertEqual(pose.orientation.w,1.)
        self.assertAlmostEqual(actual['table'].primitive_poses[0].orientation.x, 2**-.5, places=5)

    def test_invalid_geometry_rejected(self):
        for key,value in [('size',[1,0,1]),('xyz',[0,float('nan'),0]),('color',[2,0,0,1])]:
            config=copy.deepcopy(self.config);config['objects'][0][key]=value
            with self.assertRaises(ValueError): scene_from_config(config)
        config=copy.deepcopy(self.config);config['objects'].append(config['objects'][0])
        with self.assertRaises(ValueError): scene_from_config(config)
        config=copy.deepcopy(self.config);config['frame_id']='base_link'
        with self.assertRaises(ValueError): scene_from_config(config)

    def test_model_and_optional_tool(self):
        for stub in (False,True):
            model=self.model(stub)
            links=[l.attrib['name'] for l in model.findall('link')]
            self.assertEqual(len(links),len(set(links)))
            self.assertIn('table_link',links)
            self.assertEqual('gripper_tcp' in links,stub)
            # Table collision belongs to world scene; never the robot ACM/self model.
            self.assertIsNone(model.find("link[@name='table_link']/collision"))
            joints=model.findall('ros2_control/joint')
            positions={j.attrib['name']:float(j.find("state_interface[@name='position']/param").text)
                       for j in joints}
            self.assertAlmostEqual(positions['elbow_joint'],-0.0215)  # = named_targets.home
        mesh=self.model().find("link[@name='table_link']/visual/geometry/mesh").attrib['filename']
        self.assertTrue((self.share/mesh.split('package://cablebot_description/')[1]).is_file())

    def test_launch_model_consistency_and_real_mode_isolation(self):
        spec=importlib.util.spec_from_file_location('robot',ROOT/'src/cablebot_bringup/launch/robot_sim.launch.py')
        robot=importlib.util.module_from_spec(spec);spec.loader.exec_module(robot)
        def context(**overrides):
            c=LaunchContext();c.launch_configurations.update(robot_mode='fake',robot_ip='',robot_calibration='',
                pickup_config='',tcp_link='tool0',execute='false',scene_ready='false',launch_rviz='false',
                simulation_scene='auto',end_effector_stub='false');c.launch_configurations.update(overrides);return c
        c=context();actions=robot.start(c)
        include=next(a for a in actions[0].execute(c) if type(a).__name__=='IncludeLaunchDescription')
        path=dict(include.launch_arguments)['description_file']
        driver_model=ET.fromstring(xacro.process_file(path,mappings={'name':'ur','ur_type':'ur5e',
            'use_fake_hardware':'true','safety_limits':'true'}).toxml())
        moveit_model=ET.fromstring(evaluate_parameters(c,actions[1]._Node__parameters)[0]['robot_description'])
        self.assertEqual(ET.tostring(driver_model),ET.tostring(moveit_model))
        endpoint=evaluate_parameters(c,actions[2]._Node__parameters)[-1]
        self.assertEqual(set(endpoint['required_scene_objects']),{o['id'] for o in self.config['objects']})
        self.assertFalse(endpoint['execution_enabled'])
        stub_context=context(end_effector_stub='true',tcp_link='gripper_tcp')
        stub_actions=robot.start(stub_context)
        semantic=ET.fromstring(evaluate_parameters(stub_context,stub_actions[1]._Node__parameters)[1]['robot_description_semantic'])
        pairs=[c for c in semantic.findall('disable_collisions')
               if 'end_effector_stub_link' in (c.attrib['link1'],c.attrib['link2'])]
        self.assertEqual(len(pairs),1)
        self.assertEqual({pairs[0].attrib['link1'],pairs[0].attrib['link2']},
                         {'wrist_3_link','end_effector_stub_link'})
        # Real + explicit simulation_scene:=true is now allowed (see test_motion_description).
        for overrides in ({'robot_mode':'real','end_effector_stub':'true'},
                          {'simulation_scene':'false','end_effector_stub':'true'}):
            with self.assertRaises(ValueError):robot.start(context(**overrides))


if __name__=='__main__': unittest.main()
