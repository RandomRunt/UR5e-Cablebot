// Dashboard layout. Vital area (fits one screen): top-down workspace map as the background, cameras stacked
// on the left, mission top right. Debugging groups follow below. To add a panel, write a
// module in panels/ that returns a Panel and place it below.
import { config } from './config.js';
import { RosConnection } from './ros.js';
import { Group } from './panel.js';
import { Session } from './session.js';
import { missionPanel } from './panels/mission.js';
import { detectionsPanel } from './panels/detections.js';
import { workspaceView } from './panels/workspace.js';
import { forcePanel } from './panels/force.js';
import { cameraPanel } from './panels/camera.js';
import { gripperControlPanel, fsrPanel } from './panels/gripper.js';
import { logPanel } from './panels/log.js';
import { sessionControls, sessionDetailsPanel } from './panels/launcher.js';

const ros = new RosConnection(config.rosbridgeUrl);
const session = new Session(ros);

// Header: Sim/Real session controls.
sessionControls(ros, session, document.getElementById('session'));

// Vital area.
const cameras = document.getElementById('cameras');
cameras.append(
  cameraPanel({ id: 'camera-a', title: 'Camera A', topic: '/yolo/debug_image', session }).element,
  cameraPanel({ id: 'camera-b', title: 'Camera B', topic: '/depth/debug_image', session }).element);
const mission = document.getElementById('mission');
mission.append(missionPanel(ros, session).element);
// Fitted into the part of the screen the camera and mission overlays leave free.
workspaceView(ros, document.getElementById('workspace-layer'), { avoid: [cameras, mission], session });

// Debugging, below the vital area.
const debug = document.getElementById('debug-groups');
const layout = [
  { id: 'debug-sensors', title: 'Sensors', panels: [detectionsPanel(ros), forcePanel(ros), fsrPanel(ros)] },
  { id: 'debug-control', title: 'Control and logs',
    panels: [gripperControlPanel(ros), sessionDetailsPanel(ros, session), logPanel(ros)] },
];
const groups = layout.map(({ id, title, panels }) => {
  const group = new Group(debug, { id, title });
  panels.forEach((panel) => group.add(panel));
  return group;
});

// Connection indicator.
const connection = document.getElementById('connection');
ros.onStatus((connected) => {
  connection.textContent = connected ? 'ROS' : 'ROS offline';
  connection.title = connected ? `Connected to ${config.rosbridgeUrl}` : `Retrying ${config.rosbridgeUrl}`;
  connection.dataset.tone = connected ? 'ok' : 'bad';
});

// Stop everything: arm, mission and gripper, in parallel.
const stopAll = document.getElementById('stop-all');
const stopResult = document.getElementById('stop-result');
stopAll.addEventListener('click', async () => {
  const results = await Promise.allSettled(['/motion/stop', '/mission/stop', '/gripper/stop']
    .map((name) => ros.trigger(name, 5000).then((r) => `${name}: ${r.success ? 'ok' : r.message}`)));
  stopResult.textContent = results.map((r) => (r.status === 'fulfilled' ? r.value : r.reason.message)).join(' · ');
  stopResult.title = stopResult.textContent;
});

// Expand / collapse every debugging panel.
document.getElementById('expand-all').addEventListener('click', () => groups.forEach((g) => {
  g.setCollapsed(false);
  g.panels.forEach((p) => p.setCollapsed(false));
}));
document.getElementById('collapse-all').addEventListener('click', () => groups.forEach((g) => {
  g.panels.forEach((p) => p.setCollapsed(true));
}));
