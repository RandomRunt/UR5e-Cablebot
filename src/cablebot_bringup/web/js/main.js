// Dashboard layout: groups of related panels. Add a panel by writing a module in
// panels/ that returns a Panel, then adding it to a group below.
import { config } from './config.js';
import { RosConnection } from './ros.js';
import { Group } from './panel.js';
import { missionPanel } from './panels/mission.js';
import { detectionsPanel } from './panels/detections.js';
import { rvizPanel } from './panels/rviz.js';
import { motionPanel } from './panels/motion.js';
import { forcePanel } from './panels/force.js';
import { cameraPanel } from './panels/camera.js';
import { gripperControlPanel, fsrPanel } from './panels/gripper.js';
import { logPanel } from './panels/log.js';
import { launcherPanel, urRobotPanel } from './panels/launcher.js';
import { Session } from './session.js';

const ros = new RosConnection(config.rosbridgeUrl);
const session = new Session(ros);
const main = document.querySelector('main');

const layout = [
  { id: 'session', title: 'Session', panels: [launcherPanel(ros, session), urRobotPanel(ros, session)] },
  { id: 'mission', title: 'Mission', panels: [missionPanel(ros, session), detectionsPanel(ros)] },
  { id: 'robot', title: 'Robot', panels: [rvizPanel(), motionPanel(ros, session), forcePanel(ros)] },
  { id: 'perception', title: 'Perception', panels: [
    cameraPanel({ id: 'camera-a', title: 'Camera A', topic: '/yolo/debug_image' }),
    cameraPanel({ id: 'camera-b', title: 'Camera B', topic: '/depth/debug_image' })] },
  { id: 'gripper', title: 'Gripper', panels: [gripperControlPanel(ros), fsrPanel(ros)] },
  { id: 'system', title: 'System', panels: [logPanel(ros)] },
];
const groups = layout.map(({ id, title, panels }) => {
  const group = new Group(main, { id, title });
  panels.forEach((panel) => group.add(panel));
  return group;
});

// Connection indicator.
const connection = document.getElementById('connection');
ros.onStatus((connected) => {
  connection.textContent = connected ? 'ROS connected' : 'ROS disconnected – retrying';
  connection.dataset.tone = connected ? 'ok' : 'bad';
});

// Stop everything: arm, mission and gripper, in parallel.
const stopAll = document.getElementById('stop-all');
const stopResult = document.getElementById('stop-result');
stopAll.addEventListener('click', async () => {
  const results = await Promise.allSettled(['/motion/stop', '/mission/stop', '/gripper/stop']
    .map((name) => ros.trigger(name, 5000).then((r) => `${name}: ${r.success ? 'ok' : r.message}`)));
  stopResult.textContent = results.map((r) => (r.status === 'fulfilled' ? r.value : r.reason.message)).join(' · ');
});

// Expand / collapse every panel.
document.getElementById('expand-all').addEventListener('click', () => groups.forEach((g) => {
  g.setCollapsed(false);
  g.panels.forEach((p) => p.setCollapsed(false));
}));
document.getElementById('collapse-all').addEventListener('click', () => groups.forEach((g) => {
  g.panels.forEach((p) => p.setCollapsed(true));
}));
