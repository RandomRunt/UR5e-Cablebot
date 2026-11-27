"""Browser dashboard: rosbridge, camera streams, the static page and (optionally) RViz.

Everything binds to 127.0.0.1, so the dashboard is reachable only on the machine
running ROS. Open http://localhost:8000 after starting this launch.

By default the page shows a top-down workspace map (planning scene, /cablebot/markers,
motion target and the gripper from tcp_pose) instead of RViz, and sessions started
from the page run without RViz.

RViz in the browser (rviz_view:=true): this launch starts a virtual X display (Xvfb, default :99) and
shares it through x11vnc + noVNC. Start the robot launch afterwards with that display
so its RViz window appears there, e.g.

    scripts/cablebot.sh web                     # first
    DISPLAY=:99 scripts/cablebot.sh sim-mission # then; RViz shows in the dashboard

rviz_view:=false skips the virtual display. Needs apt packages: ros-humble-rosbridge-suite,
ros-humble-web-video-server, and for the RViz view xvfb, x11vnc, novnc, websockify.
"""
import os
import shutil

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HOST = '127.0.0.1'
NOVNC_DIRS = ('/usr/share/novnc', '/usr/share/webapps/novnc')


def start(context):
    value = lambda name: LaunchConfiguration(name).perform(context)
    web_root = os.path.join(get_package_share_directory('cablebot_bringup'), 'web')
    actions = [
        Node(package='rosbridge_server', executable='rosbridge_websocket', name='rosbridge_websocket',
             output='screen', parameters=[{'port': int(value('rosbridge_port')), 'address': HOST}]),
        Node(package='web_video_server', executable='web_video_server', name='web_video_server',
             output='screen', parameters=[{'port': int(value('video_port')), 'address': HOST}]),
        # Starts/stops the sim or real robot session from the page (cablebot.sh web exports CABLEBOT_ROOT).
        Node(package='cablebot_bringup', executable='launch_manager', name='launch_manager', output='screen',
             parameters=[{'display': value('display'), 'root': os.environ.get('CABLEBOT_ROOT', ''),
                          'session_rviz': value('rviz_view').lower() == 'true',
                          'desktop_rviz': value('desktop_rviz').lower() == 'true'}]),
        # Gripper position for the page's workspace map (5 Hz, from TF).
        Node(package='cablebot_bringup', executable='tcp_pose', name='tcp_pose', output='screen'),
        ExecuteProcess(name='dashboard_http', output='screen',
                       cmd=['python3', '-m', 'http.server', value('port'), '--bind', HOST, '--directory', web_root]),
        LogInfo(msg='Dashboard: http://localhost:%s' % value('port')),
    ]
    if value('rviz_view').lower() != 'true':
        return actions
    display = value('display')
    missing = [tool for tool in ('Xvfb', 'x11vnc', 'websockify') if shutil.which(tool) is None]
    novnc = next((d for d in NOVNC_DIRS if os.path.isfile(os.path.join(d, 'vnc.html'))), None)
    if missing or novnc is None:
        needed = missing + ([] if novnc else ['novnc'])
        return actions + [LogInfo(msg='RViz view disabled, missing: %s (sudo apt install xvfb x11vnc novnc websockify)'
                                      % ', '.join(needed))]
    socket = '/tmp/.X11-unix/X' + display.lstrip(':').split('.')[0]
    return actions + [
        ExecuteProcess(name='rviz_display', output='screen',
                       cmd=['Xvfb', display, '-screen', '0', value('screen'), '-nolisten', 'tcp']),
        # x11vnc needs the display to exist: wait for Xvfb's socket (up to 10 s). On a Wayland
        # desktop x11vnc exits ("Wayland display server detected") although it only shares the
        # Xvfb display, so it runs without the Wayland session variables.
        ExecuteProcess(name='rviz_vnc', output='screen', cmd=['bash', '-c',
            'for i in $(seq 100); do [ -e %s ] && break; sleep 0.1; done; '
            'exec env -u WAYLAND_DISPLAY XDG_SESSION_TYPE=x11 '
            'x11vnc -display %s -localhost -rfbport %s -forever -shared -nopw -quiet -noxdamage'
            % (socket, display, value('vnc_port'))]),
        ExecuteProcess(name='rviz_novnc', output='screen',
                       cmd=['websockify', '--web', novnc, '%s:%s' % (HOST, value('novnc_port')),
                            '%s:%s' % (HOST, value('vnc_port'))]),
        LogInfo(msg='RViz view: start the robot launch with DISPLAY=%s so RViz appears in the dashboard' % display),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='8000', description='Dashboard page'),
        DeclareLaunchArgument('rosbridge_port', default_value='9090'),
        DeclareLaunchArgument('video_port', default_value='8080', description='web_video_server camera streams'),
        # Default off: the page's top-down workspace map replaces RViz (much lighter). true = the old
        # RViz view (virtual display + noVNC, and dashboard sessions start RViz on it).
        DeclareLaunchArgument('rviz_view', default_value='false', choices=['true', 'false'],
                              description='Virtual display + noVNC so RViz shows in the dashboard'),
        # Sessions started from the page also open the normal RViz application in its own window
        # on this desktop (not in the page). false = no RViz, the page's workspace map only.
        DeclareLaunchArgument('desktop_rviz', default_value='true', choices=['true', 'false'],
                              description='Page-started sessions open the RViz window on the desktop'),
        DeclareLaunchArgument('display', default_value=':99', description='Virtual X display for RViz'),
        # Matches the RViz window in config/cablebot_dashboard.rviz (1280 x 690 at y 30). RViz is
        # software-rendered here, so a small screen keeps it, x11vnc and the browser light;
        # screen:=2560x1440x24 gives the old large view.
        DeclareLaunchArgument('screen', default_value='1280x720x24'),
        DeclareLaunchArgument('vnc_port', default_value='5900'),
        DeclareLaunchArgument('novnc_port', default_value='6080'),
        OpaqueFunction(function=start),
    ])
