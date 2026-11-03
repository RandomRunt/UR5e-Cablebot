"""Pure-Python pose helpers shared by the mission and the representative path.

Quaternions are (x, y, z, w). No ROS graph access.
"""
import math

from geometry_msgs.msg import Pose


def q_multiply(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw*bx + ax*bw + ay*bz - az*by,
            aw*by - ax*bz + ay*bw + az*bx,
            aw*bz + ax*by - ay*bx + az*bw,
            aw*bw - ax*bx - ay*by - az*bz)


def q_from_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll/2), math.sin(roll/2)
    cp, sp = math.cos(pitch/2), math.sin(pitch/2)
    cy, sy = math.cos(yaw/2), math.sin(yaw/2)
    return (sr*cp*cy - cr*sp*sy, cr*sp*cy + sr*cp*sy, cr*cp*sy - sr*sp*cy, cr*cp*cy + sr*sp*sy)


def q_rotate(q, v):
    x, y, z, w = q
    a = (x, y, z)
    cross = lambda p, r: (p[1]*r[2]-p[2]*r[1], p[2]*r[0]-p[0]*r[2], p[0]*r[1]-p[1]*r[0])
    c = cross(a, v)
    d = cross(a, c)
    return tuple(v[i] + 2*w*c[i] + 2*d[i] for i in range(3))


def q_normalise(q):
    n = math.sqrt(sum(v*v for v in q))
    if not math.isfinite(n) or n < 1e-9:
        raise ValueError('Invalid quaternion')
    return tuple(v/n for v in q)


def make_pose(xyz, q):
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = map(float, xyz)
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = map(float, q)
    return pose


def offset_pose(pose, local_offset):
    """Translate pose along its OWN axes."""
    q = (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w)
    d = q_rotate(q, local_offset)
    p = pose.position
    return make_pose((p.x + d[0], p.y + d[1], p.z + d[2]), q)


def tool_pose_at_frame(frame_xyz, frame_q, grasp_rpy, tcp_offset):
    """TCP pose whose orientation is frame * grasp_rpy, shifted along the frame's axes."""
    q = q_normalise(q_multiply(frame_q, q_from_rpy(*grasp_rpy)))
    d = q_rotate(frame_q, tcp_offset)
    return make_pose([frame_xyz[i] + d[i] for i in range(3)], q)


def pose_q(pose):
    o = pose.orientation
    return (o.x, o.y, o.z, o.w)


def port_tcp_pose(port_xyz, port_q, grasp_rpy, tip_offset, tip_height):
    """TCP pose that puts the held plug tip `tip_height` above the port opening.

    The port frame's +z is the insertion direction. tip_height > 0 is outside the
    port, < 0 is inserted. The plug tip lies `tip_offset` from the TCP.
    """
    return tool_pose_at_frame(port_xyz, port_q, grasp_rpy, (0.0, 0.0, -(tip_height + tip_offset)))


def pick_tool_q(tip_yaw):
    """Tool orientation for grasping a plug lying flat on the table.

    `tip_yaw` is the direction (rad, base frame) the plug TIP points along the
    table. The tool points straight down and its x axis points away from the tip,
    so the plug tip lies along -tool x, as port_tcp_pose/port_grasp_rpy expect.
    Grasp yaw therefore does not affect insertion: the plug's pose relative to the
    TCP is the same for every cable direction.
    """
    return q_normalise(q_from_rpy(0.0, math.pi, tip_yaw))


def plug_tip_yaw(q):
    """Direction (rad) along the table of a detection frame's +x (= plug tip)."""
    v = q_rotate(q_normalise(q), (1.0, 0.0, 0.0))
    if math.hypot(v[0], v[1]) < 0.5:
        raise ValueError('Plug axis is not lying along the table')
    return math.atan2(v[1], v[0])

