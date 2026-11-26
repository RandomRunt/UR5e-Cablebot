// Endpoints of the services started by web.launch.py. Override with URL query
// parameters, e.g. ?rosbridge_port=9091&video_port=8081&novnc_port=6081.
const query = new URLSearchParams(window.location.search);
const host = window.location.hostname || 'localhost';
const port = (name, fallback) => query.get(name) || fallback;

export const config = {
  rosbridgeUrl: `ws://${host}:${port('rosbridge_port', 9090)}`,
  videoUrl: `http://${host}:${port('video_port', 8080)}`,
  novncUrl: `http://${host}:${port('novnc_port', 6080)}`,
  rvizDisplay: query.get('display') || ':99',
};

// Mission stages, in order. Must match STEPS in cablebot_mission/sequence.py.
export const MISSION_STEPS = [
  'home', 'scan_workspace', 'move_cable', 'observe_depth', 'open_gripper', 'approach',
  'close_gripper', 'lift', 'move_fixture', 'observe_ports', 'refine_port', 'move_insert', 'pre_insert',
  'insert', 'release', 'retreat', 'return_home',
];

// Image topics offered by the camera panels (web_video_server MJPEG streams).
export const CAMERA_TOPICS = [
  '/yolo/debug_image',
  '/depth/debug_image',
  '/camera/camera/color/image_raw',
];
