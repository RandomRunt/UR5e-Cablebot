"""Apply scoped simulation obstacles to MoveIt; never claims deployment readiness."""
import math
import yaml
import rclpy
from rclpy.node import Node
from moveit_msgs.msg import CollisionObject, ObjectColor, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from geometry_msgs.msg import Pose
from shape_msgs.msg import SolidPrimitive


def scene_from_config(config):
    if not isinstance(config, dict) or config.get('frame_id') != 'world':
        raise ValueError('Simulation scene must use the shared UR world frame')
    objects = config.get('objects')
    if not isinstance(objects, list) or not objects:
        raise ValueError('Simulation scene requires objects')
    scene = PlanningScene(is_diff=True)
    scene.robot_state.is_diff = True
    seen = set()
    for item in objects:
        name = item['id']
        if not isinstance(name, str) or not name or name in seen:
            raise ValueError('Scene IDs must be unique nonempty strings')
        seen.add(name)
        for key, count in (('size', 3), ('xyz', 3), ('rpy', 3), ('color', 4)):
            values = item[key]
            if len(values) != count or any(type(v) not in (int, float) or not math.isfinite(v) for v in values):
                raise ValueError('Invalid scene ' + key)
        if any(v <= 0 for v in item['size']) or any(not 0 <= v <= 1 for v in item['color']):
            raise ValueError('Invalid size/color')
        obj = CollisionObject(id=name, operation=CollisionObject.ADD)
        obj.header.frame_id = config['frame_id']
        obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(map(float, item['size'])))]
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = map(float, item['xyz'])
        roll, pitch, yaw = (v/2 for v in item['rpy'])
        cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
        pose.orientation.x = sr*cp*cy - cr*sp*sy
        pose.orientation.y = cr*sp*cy + sr*cp*sy
        pose.orientation.z = cr*cp*sy - sr*sp*cy
        pose.orientation.w = cr*cp*cy + sr*sp*sy
        obj.primitive_poses = [pose]
        scene.world.collision_objects.append(obj)
        color = ObjectColor(id=name)
        color.color.r, color.color.g, color.color.b, color.color.a = map(float, item['color'])
        scene.object_colors.append(color)
    return scene


class SimulationScene(Node):
    def __init__(self):
        super().__init__('simulation_scene')
        self.declare_parameter('scene_file', '')
        with open(self.get_parameter('scene_file').value) as stream:
            self.scene = scene_from_config(yaml.safe_load(stream))
        self.client = self.create_client(ApplyPlanningScene, '/apply_planning_scene')
        self.pending = None
        self.timer = self.create_timer(1.0, self.apply)
        self.get_logger().warning('SIMULATION REFERENCE geometry only; not measured or validated for deployment')

    def apply(self):
        if self.pending is not None:
            if not self.pending.done():
                return
            try:
                if self.pending.result().success:
                    self.get_logger().info('Simulation table + four safety boxes accepted by MoveIt')
                    self.timer.cancel()
                    return
            except Exception as ex:
                self.get_logger().error(str(ex))
            self.pending = None
        if self.client.service_is_ready():
            self.pending = self.client.call_async(ApplyPlanningScene.Request(scene=self.scene))


def main(args=None):
    rclpy.init(args=args)
    node = SimulationScene()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
