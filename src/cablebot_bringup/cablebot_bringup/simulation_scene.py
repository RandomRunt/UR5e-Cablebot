"""Apply table/safety-box and PC/backplate obstacles to MoveIt.

Never claims deployment readiness: scene_ready remains an operator assertion.
Accepts the reference simulation scene format and the workcell format
(cablebot_description/config/workcell.yaml); both share the UR world frame.
"""
import math
import yaml
import rclpy
from rclpy.node import Node
from moveit_msgs.msg import CollisionObject, ObjectColor, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from geometry_msgs.msg import Pose
from shape_msgs.msg import SolidPrimitive


def quaternion_from_rpy(roll, pitch, yaw):
    roll, pitch, yaw = roll/2, pitch/2, yaw/2
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    return (sr*cp*cy - cr*sp*sy, cr*sp*cy + sr*cp*sy, cr*cp*sy - sr*sp*cy, cr*cp*cy + sr*sp*sy)


def rotate(q, v):
    x, y, z, w = q
    a = (x, y, z)
    cross = lambda p, r: (p[1]*r[2]-p[2]*r[1], p[2]*r[0]-p[0]*r[2], p[0]*r[1]-p[1]*r[0])
    c = cross(a, v)
    d = cross(a, c)
    return tuple(v[i] + 2*w*c[i] + 2*d[i] for i in range(3))


def workcell_objects(config):
    """Convert workcell.yaml (PC case + backplate) to simulation-scene object items."""
    if not isinstance(config, dict) or config.get('frame_id') != 'world':
        raise ValueError('Workcell must use the shared UR world frame')
    items = []
    for name in ('pc_case', 'backplate'):
        part = config.get(name)
        if not isinstance(part, dict):
            raise ValueError('Workcell requires ' + name)
        xyz = list(part['xyz'])
        if name == 'backplate':
            # Backplate origin is its outer face; the box extends INTO the PC (+z).
            offset = rotate(quaternion_from_rpy(*part['rpy']), (0.0, 0.0, part['size'][2]/2))
            xyz = [xyz[i] + offset[i] for i in range(3)]
        items.append({'id': name, 'size': part['size'], 'xyz': xyz,
                      'rpy': part['rpy'], 'color': part['color']})
    return items


def scene_from_configs(configs):
    """Merge several scene/workcell configs into one planning-scene diff."""
    objects = []
    for config in configs:
        if isinstance(config, dict) and 'pc_case' in config:
            objects.extend(workcell_objects(config))
        elif isinstance(config, dict) and isinstance(config.get('objects'), list):
            if config.get('frame_id') != 'world':
                raise ValueError('Simulation scene must use the shared UR world frame')
            objects.extend(config['objects'])
        else:
            raise ValueError('Unrecognised scene file')
    return scene_from_config({'frame_id': 'world', 'objects': objects})


def object_ids(configs):
    return [o.id for o in scene_from_configs(configs).world.collision_objects]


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
        (pose.orientation.x, pose.orientation.y,
         pose.orientation.z, pose.orientation.w) = quaternion_from_rpy(*item['rpy'])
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
        self.declare_parameter('scene_files', [''])
        files = [f for f in self.get_parameter('scene_files').value if f]
        if self.get_parameter('scene_file').value:
            files.insert(0, self.get_parameter('scene_file').value)
        if not files:
            raise ValueError('No scene_file/scene_files given')
        configs = []
        for filename in files:
            with open(filename) as stream:
                configs.append(yaml.safe_load(stream))
        self.scene = scene_from_configs(configs)
        self.ids = [o.id for o in self.scene.world.collision_objects]
        self.client = self.create_client(ApplyPlanningScene, '/apply_planning_scene')
        self.pending = None
        self.timer = self.create_timer(1.0, self.apply)
        self.get_logger().warning('Scene objects %s are reference/placeholder geometry until measured; '
                                    'scene_ready stays an operator assertion' % self.ids)

    def apply(self):
        if self.pending is not None:
            if not self.pending.done():
                return
            try:
                if self.pending.result().success:
                    self.get_logger().info('Collision objects accepted by MoveIt: ' + ', '.join(self.ids))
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
