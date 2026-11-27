// Top-down workspace map: the vital-area background in place of RViz. Looking down on
// base_link (x up, away from the robot; y to the left). It draws what RViz showed, from the
// same sources: MoveIt planning-scene objects (polled), /cablebot/markers (detections with
// their confidence labels, cable outlines), /representative_path/targets, the motion target,
// and the gripper from /dashboard/tcp_pose (x-y marker, z as text). Redraws only on change.
// Click a cable, then a port, then Confirm: /mission/select (one cycle). Closed ports from
// /mission/targets get a red cross; a mission stopped by a choice conflict asks to choose again.
import { config } from '../config.js';
import { el, fmt } from '../panel.js';

const MARKER_TOPICS = ['/cablebot/markers', '/representative_path/targets'];
const MAP_FRAMES = new Set(['', 'base_link', 'world']);  // world = base_link origin (workcell.yaml)
const SCENE_POLL_MS = 2000;
const TCP_STALE_S = 1.5;
const DEFAULT_BOUNDS = { xmin: -0.12, xmax: 0.85, ymin: -0.25, ymax: 0.65 };  // table area around the robot
const REACH_M = 0.85;  // UR5e
// Everything is drawn in metres (true relative size); only labels and the gripper symbol are in pixels.
const COLOURS = { background: '#d9c4a3', grid: '#5a3d1a14', gridMajor: '#5a3d1a2b', ink: '#2b2118',
  muted: '#6b5a45', gripper: '#3a3a3a', gripperStale: '#9a9a9a' };
// Port openings (metres, narrow x wide, from cablebot_description/config/workcell.yaml); the wide
// side runs along the port frame's +y (PortDetection).
const PORT_OPENINGS = { usb_a: [0.0045, 0.0125], rj45: [0.0115, 0.0145] };
const PORT_COLOURS = { usb_a: '#1a66ff', rj45: '#e0a800' };
// Debounce: a detection stays on the map this long after it was last seen, so objects that YOLO
// drops for a few frames do not flicker; one that is really gone (moved out of view) leaves
// after it. Drawn faded once it has not been seen for DETECTION_FADE_S.
const DETECTION_HOLD_S = 4.0;
const DETECTION_FADE_S = 1.5;
// Whole-workspace updates only while the camera has the global view: the mission is at its
// home / scan_workspace stages (or has not started, or is complete). In every other stage the
// camera is close to the table, so only detections inside its local view (a circle below the
// camera, from the TCP position and height) are added, updated or expired; everything outside
// stays on the map as it was last seen from home.
const GLOBAL_VIEW_STAGES = new Set(['home', 'scan_workspace', 'complete']);
const CAMERA_FROM_TCP = { x: -0.073, y: 0, z: -0.126 };  // D435 in the gripper_tcp frame (workcell.yaml / gripper.yaml)
const LOCAL_VIEW_PER_HEIGHT = 0.5;   // local view radius per metre of camera height above the table
const LOCAL_VIEW_MAX = 0.35;         // m
const HELD_MARKER_TOPIC = '/cablebot/markers';  // detection markers; path targets keep their own lifetime
const HIDDEN_SCENE = /wall|ceiling/i;  // safety planes stay in MoveIt but are not drawn
// visualization_msgs/Marker types.
const T = { ARROW: 0, CUBE: 1, SPHERE: 2, CYLINDER: 3, LINE_STRIP: 4, LINE_LIST: 5, CUBE_LIST: 6,
  SPHERE_LIST: 7, POINTS: 8, TEXT: 9 };

// --- geometry -------------------------------------------------------------------------
const IDENTITY = { position: { x: 0, y: 0, z: 0 }, orientation: { x: 0, y: 0, z: 0, w: 1 } };
function rotate(q, v) {
  const { x, y, z, w } = q;
  const cx = y * v.z - z * v.y, cy = z * v.x - x * v.z, cz = x * v.y - y * v.x;
  const dx = y * cz - z * cy, dy = z * cx - x * cz, dz = x * cy - y * cx;
  return { x: v.x + 2 * (w * cx + dx), y: v.y + 2 * (w * cy + dy), z: v.z + 2 * (w * cz + dz) };
}
function multiply(a, b) {
  return { x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y, y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
    z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w, w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z };
}
function compose(a, b) {
  const p = rotate(a.orientation, b.position);
  return { position: { x: a.position.x + p.x, y: a.position.y + p.y, z: a.position.z + p.z },
    orientation: multiply(a.orientation, b.orientation) };
}
const transform = (pose, v) => {
  const p = rotate(pose.orientation, v);
  return { x: pose.position.x + p.x, y: pose.position.y + p.y, z: pose.position.z + p.z };
};
// Footprint of a box seen from above: convex hull of its 8 corners projected on x-y.
function boxFootprint(pose, size) {
  const pts = [];
  for (const sx of [-0.5, 0.5]) for (const sy of [-0.5, 0.5]) for (const sz of [-0.5, 0.5]) {
    pts.push(transform(pose, { x: sx * size[0], y: sy * size[1], z: sz * size[2] }));
  }
  return hull(pts);
}
function hull(points) {
  const p = points.map((v) => [v.x, v.y]).sort((a, b) => a[0] - b[0] || a[1] - b[1]);
  const cross = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
  const lower = [], upper = [];
  for (const q of p) { while (lower.length > 1 && cross(lower.at(-2), lower.at(-1), q) <= 0) lower.pop(); lower.push(q); }
  for (const q of p.reverse()) { while (upper.length > 1 && cross(upper.at(-2), upper.at(-1), q) <= 0) upper.pop(); upper.push(q); }
  return lower.slice(0, -1).concat(upper.slice(0, -1)).map(([x, y]) => ({ x, y }));
}
const rgba = (c, alpha = 1) => `rgba(${Math.round(c.r * 255)},${Math.round(c.g * 255)},${Math.round(c.b * 255)},${(c.a ?? 1) * alpha})`;
const lifetimeSeconds = (d) => (d ? d.sec + d.nanosec * 1e-9 : 0);

// --- view -----------------------------------------------------------------------------
export function workspaceView(ros, container, { avoid = [], session = null } = {}) {
  const canvas = el('canvas', { class: 'workspace' });
  const tip = el('div', { class: 'map-tip', hidden: '' });
  const counts = el('span', {});
  const fit = el('button', { class: 'btn small', type: 'button', title: 'Fit the workspace (or double-click the map)' }, 'Fit');
  const rviz = el('a', { class: 'btn small', href: `${config.novncUrl}/vnc.html?autoconnect=true&resize=scale`,
    target: '_blank', rel: 'noopener', title: 'Only with web.launch rviz_view:=true' }, 'RViz');
  const viewMode = el('span', { title: 'Detections refresh the whole map only from home / the workspace scan; '
    + 'during close-ups only the area under the camera is updated' });
  const legend = el('div', { class: 'map-legend' }, el('span', {}, 'Top-down · grid 0.1 m'), viewMode, counts, fit, rviz);
  const choiceText = el('span', {});
  const confirmChoice = el('button', { class: 'btn small primary', type: 'button' }, 'Confirm');
  const clearChoice = el('button', { class: 'btn small', type: 'button' }, 'Clear');
  const choice = el('div', { class: 'map-choice' }, choiceText, confirmChoice, clearChoice);
  container.append(canvas, tip, choice, legend);

  const markers = new Map();  // "topic|ns|id" -> { m, expires }
  // Keyed by where the object is, not by the detector's id: YOLO numbers its detections per
  // frame, so an id moves to another port whenever one detection drops out.
  const ports = new Map();    // place key -> { msg, expires }
  const cables = new Map();   // place key -> { msg, expires } (clickable)
  let placeCount = 0;
  const placeKey = (map, position, radius) => {
    let best = null, bestDistance = radius;
    for (const [key, entry] of map) {
      const d = Math.hypot(entry.at.x - position.x, entry.at.y - position.y);
      if (d <= bestDistance) { best = key; bestDistance = d; }
    }
    return best !== null ? best : `place${placeCount += 1}`;
  };
  let targets = { selection: null, closed: [], conflict: null };  // from the mission
  let pick = { cable: null, port: null };  // this page's choice, not yet confirmed
  let clickables = [];        // [{ sx, sy, kind, item }] rebuilt each draw
  let notice = '';            // last refusal / hint for the choice bar
  let scene = [];             // [{ id, polygon, colour, area }]
  let tcp = null;             // { pose, received }
  let mission = null;         // last /task_status
  // Where the camera can update the map now: { global: true } or { global: false, centre, radius }.
  const cameraView = () => {
    if (!mission || GLOBAL_VIEW_STAGES.has(mission.next) || (mission.next === 'move_cable' && !mission.busy)) {
      return { global: true };  // at home: before/after the scan, or between cycles
    }
    const now = performance.now() / 1000;
    // No gripper position, or the tool is not pointing down (insertion): nothing is updated.
    if (!tcp || now - tcp.received > TCP_STALE_S || rotate(tcp.pose.orientation, { x: 0, y: 0, z: 1 }).z > -0.8) {
      return { global: false, centre: null, radius: 0 };
    }
    const camera = transform(tcp.pose, CAMERA_FROM_TCP);
    return { global: false, centre: camera, radius: Math.min(LOCAL_VIEW_MAX, LOCAL_VIEW_PER_HEIGHT * Math.max(0, camera.z)) };
  };
  const inView = (zone, at) => zone.global
    || (zone.centre !== null && Math.hypot(at.x - zone.centre.x, at.y - zone.centre.y) <= zone.radius);
  // Where a marker is: its points' centre for line/list markers, else its pose.
  const markerAt = (m) => {
    if (!m.points || !m.points.length) return m.pose.position;
    const sum = m.points.reduce((a, q) => ({ x: a.x + q.x, y: a.y + q.y, z: a.z + q.z }), { x: 0, y: 0, z: 0 });
    return transform(m.pose, { x: sum.x / m.points.length, y: sum.y / m.points.length, z: sum.z / m.points.length });
  };
  let target = null;          // pose
  let otherFrames = 0;
  let view = null;            // { ox, oy, s }: screen = (ox - y*s, oy - x*s)
  let userMoved = false;
  let hits = [];              // [{ sx, sy, lines }] for hover, rebuilt each draw
  let placed = [];            // label rectangles drawn this frame
  let pending = false;

  const redraw = () => {
    if (pending) return;
    pending = true;
    requestAnimationFrame(() => { pending = false; draw(); });
  };

  // Fit the bounds into the part of the map not covered by the overlays.
  const fitView = () => {
    const rect = canvas.getBoundingClientRect();
    let left = 0, right = rect.width;
    for (const element of avoid) {
      const r = element.getBoundingClientRect();
      if (!r.width) continue;
      if (r.left - rect.left < rect.width / 2) left = Math.max(left, r.right - rect.left + 8);
      else right = Math.min(right, r.left - rect.left - 8);
    }
    if (right - left < 200) { left = 0; right = rect.width; }
    const b = DEFAULT_BOUNDS;
    const s = 0.94 * Math.min((right - left) / (b.ymax - b.ymin), (rect.height - 50) / (b.xmax - b.xmin));
    const xc = (b.xmin + b.xmax) / 2, yc = (b.ymin + b.ymax) / 2;
    view = { ox: (left + right) / 2 + yc * s, oy: (rect.height - 40) / 2 + xc * s, s };
    redraw();
  };
  const toScreen = (p) => [view.ox - p.y * view.s, view.oy - p.x * view.s];
  const toWorld = (sx, sy) => ({ x: (view.oy - sy) / view.s, y: (view.ox - sx) / view.s });

  // --- data -------------------------------------------------------------------------
  for (const topic of MARKER_TOPICS) {
    ros.subscribe(topic, 'visualization_msgs/msg/MarkerArray', (msg) => {
      const now = performance.now() / 1000;
      for (const m of msg.markers) {
        if (m.action === 3) {  // DELETEALL
          for (const key of markers.keys()) if (key.startsWith(`${topic}|`)) markers.delete(key);
          continue;
        }
        const key = `${topic}|${m.ns}|${m.id}`;
        if (m.action === 2) { markers.delete(key); continue; }
        if (!MAP_FRAMES.has(m.header.frame_id)) { otherFrames += 1; continue; }
        const life = lifetimeSeconds(m.lifetime);
        const detection = life > 0 && topic === HELD_MARKER_TOPIC;
        const at = markerAt(m);
        if (detection && !inView(cameraView(), at)) continue;  // outside the camera's local view
        const hold = topic === HELD_MARKER_TOPIC ? Math.max(life, DETECTION_HOLD_S) : life;
        markers.set(key, { m, at, seen: now, held: detection, expires: life > 0 ? now + hold : Infinity });
      }
      redraw();
    }, { queueLength: 20 });
  }
  ros.subscribe('/dashboard/tcp_pose', 'geometry_msgs/msg/PoseStamped', (msg) => {
    tcp = { pose: msg.pose, received: performance.now() / 1000 };
    redraw();
  });
  ros.subscribe('/task_status', 'std_msgs/msg/String', (msg) => {
    try { mission = JSON.parse(msg.data); } catch { return; }
    redraw();
  });
  ros.subscribe('/motion/target_pose', 'geometry_msgs/msg/PoseStamped', (msg) => {
    if (MAP_FRAMES.has(msg.header.frame_id)) { target = msg.pose; redraw(); }
  });
  // Ports at their true opening size (the RViz port arrows point straight down, so from above
  // they would only be a dot). Labels with the confidence still come from /cablebot/markers.
  ros.subscribe('/cable_pose', 'cablebot_interfaces/msg/ConnectorDetection', (msg) => {
    // Any cable can be chosen, also one whose connector head was not recognised (type unknown).
    if (!MAP_FRAMES.has(msg.header.frame_id)) return;
    const now = performance.now() / 1000;
    const at = msg.grasp_pose.position;
    if (!inView(cameraView(), at)) return;
    cables.set(placeKey(cables, at, 0.03), { msg, at, seen: now, held: true, expires: now + DETECTION_HOLD_S });
    redraw();
  }, { queueLength: 10 });
  ros.subscribe('/mission/targets', 'std_msgs/msg/String', (msg) => {
    try { targets = JSON.parse(msg.data); } catch { return; }
    updateChoice();
    redraw();
  });
  ros.subscribe('/port_pose', 'cablebot_interfaces/msg/PortDetection', (msg) => {
    if (!MAP_FRAMES.has(msg.header.frame_id) || !PORT_OPENINGS[msg.connector_type]) return;
    const now = performance.now() / 1000;
    const at = msg.pose.position;
    if (!inView(cameraView(), at)) return;
    ports.set(placeKey(ports, at, 0.012), { msg, at, seen: now, held: true, expires: now + DETECTION_HOLD_S });
    redraw();
  }, { queueLength: 10 });

  const pollScene = async () => {
    if (!ros.connected || document.hidden) return;
    try {
      // WORLD_OBJECT_GEOMETRY (16) + OBJECT_COLORS (512).
      const reply = await ros.call('/get_planning_scene', 'moveit_msgs/srv/GetPlanningScene',
        { components: { components: 16 + 512 } }, 5000);
      const colours = new Map((reply.scene.object_colors || []).map((c) => [c.id, c.color]));
      scene = [];
      for (const object of reply.scene.world.collision_objects || []) {
        if (!MAP_FRAMES.has(object.header.frame_id)) continue;
        const base = object.pose || IDENTITY;
        object.primitives.forEach((primitive, i) => {
          const pose = compose(base, object.primitive_poses[i] || IDENTITY);
          const d = primitive.dimensions;
          // BOX [x y z], SPHERE [r], CYLINDER/CONE [height r]: drawn as their bounding box from above.
          const size = primitive.type === 1 ? d : primitive.type === 2 ? [2 * d[0], 2 * d[0], 2 * d[0]]
            : [2 * d[1], 2 * d[1], d[0]];
          const polygon = boxFootprint(pose, size);
          const area = Math.abs(polygon.reduce((a, p, k) => {
            const q = polygon[(k + 1) % polygon.length];
            return a + p.x * q.y - q.x * p.y;
          }, 0)) / 2;
          scene.push({ id: object.id, polygon, colour: colours.get(object.id), area, top: pose.position.z + size[2] / 2 });
        });
      }
      scene.sort((a, b) => b.area - a.area);  // big (table) first, small objects on top
      redraw();
    } catch {
      // move_group not up yet (no session): keep the last scene.
    }
  };
  setInterval(pollScene, SCENE_POLL_MS);
  pollScene();

  // Expire markers (their lifetime, detections after the hold), fade detections not seen
  // lately, and grey out a stale gripper position.
  setInterval(() => {
    const now = performance.now() / 1000;
    let changed = false;
    const zone = cameraView();
    for (const map of [markers, ports, cables]) {
      for (const [key, entry] of map) {
        if (entry.held && !inView(zone, entry.at)) {
          // Out of the camera's local view: keep it as last seen. Its clock restarts when it
          // comes back into view, so it then gets the full hold time to be seen again.
          entry.seen = now; entry.expires = now + DETECTION_HOLD_S;
          if (entry.faded) { entry.faded = false; changed = true; }
          continue;
        }
        if (entry.expires < now) { map.delete(key); changed = true; continue; }
        const faded = entry.held && now - entry.seen > DETECTION_FADE_S;
        if (faded !== !!entry.faded) { entry.faded = faded; changed = true; }
      }
    }
    if (changed || (tcp && now - tcp.received > TCP_STALE_S)) redraw();
  }, 250);

  // --- drawing ----------------------------------------------------------------------
  function draw() {
    const ratio = window.devicePixelRatio || 1;
    const w = canvas.clientWidth, h = canvas.clientHeight;
    if (!w || !h) return;
    if (canvas.width !== Math.round(w * ratio) || canvas.height !== Math.round(h * ratio)) {
      canvas.width = Math.round(w * ratio); canvas.height = Math.round(h * ratio);
    }
    if (!view) fitView();
    const ctx = canvas.getContext('2d');
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    ctx.fillStyle = COLOURS.background;
    ctx.fillRect(0, 0, w, h);
    hits = [];
    placed = [];
    drawGrid(ctx, w, h);
    drawScene(ctx);
    drawRobotBase(ctx);
    const faded = (entry, paint) => {
      ctx.save();
      if (entry.faded) ctx.globalAlpha = 0.45;
      paint();
      ctx.restore();
    };
    for (const entry of markers.values()) faded(entry, () => drawMarker(ctx, entry.m));
    clickables = [];
    for (const entry of ports.values()) faded(entry, () => drawPort(ctx, entry.msg));
    for (const entry of cables.values()) {
      const msg = entry.msg;
      const [sx, sy] = toScreen(msg.grasp_pose.position);
      clickables.push({ sx, sy, kind: 'cable', item: msg });
      // A ring on every cable that can be chosen (the detection markers share one id, so they
      // show only one cable at a time). Dashed grey: no connector head recognised.
      const known = !!PORT_COLOURS[msg.connector_type];
      faded(entry, () => {
        ctx.strokeStyle = known ? PORT_COLOURS[msg.connector_type] : '#555555';
        ctx.lineWidth = 2;
        ctx.setLineDash(known ? [] : [4, 3]);
        ctx.beginPath(); ctx.arc(sx, sy, 9, 0, Math.PI * 2); ctx.stroke();
        ctx.setLineDash([]);
      });
      hits.push({ sx, sy, lines: [known ? `${msg.connector_type} cable` : 'cable, no connector head recognised',
        'click to choose it, then a port', `x ${fmt(msg.grasp_pose.position.x)}  y ${fmt(msg.grasp_pose.position.y)} m`] });
    }
    drawChoice(ctx);
    if (target) drawTarget(ctx, target);
    if (tcp) drawGripper(ctx, tcp);
    const zone = cameraView();
    if (!zone.global && zone.centre !== null && zone.radius > 0) {
      // The area the camera is updating now.
      const [cx, cy] = toScreen(zone.centre);
      ctx.strokeStyle = COLOURS.muted; ctx.lineWidth = 1; ctx.setLineDash([6, 5]);
      ctx.beginPath(); ctx.arc(cx, cy, zone.radius * view.s, 0, Math.PI * 2); ctx.stroke();
      ctx.setLineDash([]);
    }
    viewMode.textContent = zone.global ? 'updating: whole workspace' : zone.radius > 0
      ? 'updating: inside the dashed circle only' : 'updating: paused (camera not looking down)';
    const live = [...markers.values()].filter((e) => e.m.type === T.TEXT).length;
    counts.textContent = `scene ${scene.length} · labels ${live}${otherFrames ? ` · ${otherFrames} skipped (other frame)` : ''}`;
  }

  function drawGrid(ctx, w, h) {
    const tl = toWorld(0, 0), br = toWorld(w, h);
    const step = view.s * 0.1 < 12 ? 0.5 : 0.1;
    ctx.lineWidth = 1;
    for (let x = Math.floor(br.x / step) * step; x <= tl.x; x += step) {
      const major = Math.abs(x / 0.5 - Math.round(x / 0.5)) < 1e-6;
      ctx.strokeStyle = major ? COLOURS.gridMajor : COLOURS.grid;
      const [, sy] = toScreen({ x, y: 0 });
      ctx.beginPath(); ctx.moveTo(0, sy); ctx.lineTo(w, sy); ctx.stroke();
    }
    for (let y = Math.floor(br.y / step) * step; y <= tl.y; y += step) {
      const major = Math.abs(y / 0.5 - Math.round(y / 0.5)) < 1e-6;
      ctx.strokeStyle = major ? COLOURS.gridMajor : COLOURS.grid;
      const [sx] = toScreen({ x: 0, y });
      ctx.beginPath(); ctx.moveTo(sx, 0); ctx.lineTo(sx, h); ctx.stroke();
    }
    // Reach circle around the base.
    const [bx, by] = toScreen({ x: 0, y: 0 });
    ctx.strokeStyle = COLOURS.gridMajor;
    ctx.setLineDash([4, 4]);
    ctx.beginPath(); ctx.arc(bx, by, REACH_M * view.s, 0, Math.PI * 2); ctx.stroke();
    ctx.setLineDash([]);
  }

  function drawScene(ctx) {
    for (const object of scene) {
      if (HIDDEN_SCENE.test(object.id)) continue;
      polygon(ctx, object.polygon);
      ctx.lineWidth = 1;
      if (object.id === 'table') {
        // The background is the table surface: only its edge is drawn.
        ctx.strokeStyle = COLOURS.muted;
        ctx.stroke();
      } else {
        const c = object.colour || { r: 0.3, g: 0.6, b: 0.35, a: 0.45 };
        ctx.fillStyle = rgba(c);
        ctx.fill();
        ctx.strokeStyle = rgba({ ...c, a: 0.9 });
        ctx.stroke();
      }
      const cx = object.polygon.reduce((a, p) => a + p.x, 0) / object.polygon.length;
      const cy = object.polygon.reduce((a, p) => a + p.y, 0) / object.polygon.length;
      const [sx, sy] = toScreen({ x: cx, y: cy });
      hits.push({ sx, sy, lines: [`scene: ${object.id}`, `centre ${fmt(cx)}, ${fmt(cy)} m`, `top z ${fmt(object.top)} m`] });
    }
  }

  function drawRobotBase(ctx) {
    const [sx, sy] = toScreen({ x: 0, y: 0 });
    ctx.fillStyle = '#8c8c8c';
    ctx.beginPath(); ctx.arc(sx, sy, Math.max(6, 0.075 * view.s), 0, Math.PI * 2); ctx.fill();
    // Axes: x (red) up, y (green) left.
    const arrow = (dx, dy, colour) => {
      const [ex, ey] = toScreen({ x: dx, y: dy });
      ctx.strokeStyle = colour; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.moveTo(sx, sy); ctx.lineTo(ex, ey); ctx.stroke();
    };
    arrow(0.15, 0, '#e05050'); arrow(0, 0.15, '#50c060');
    label(ctx, sx + 8, sy + 14, ['base_link'], COLOURS.muted);
  }

  function drawMarker(ctx, m) {
    if (m.ns === 'port' && m.type === T.ARROW) return;  // drawn by drawPort at true size
    const pose = m.pose;
    const colour = rgba(m.color);
    const [px, py] = toScreen(pose.position);
    switch (m.type) {
      case T.ARROW: {
        let a, b;
        if (m.points && m.points.length === 2) { a = transform(pose, m.points[0]); b = transform(pose, m.points[1]); } else {
          a = pose.position; b = transform(pose, { x: m.scale.x, y: 0, z: 0 });
        }
        const [ax, ay] = toScreen(a), [bx, by] = toScreen(b);
        ctx.strokeStyle = colour; ctx.fillStyle = colour; ctx.lineWidth = 2;
        if (Math.hypot(bx - ax, by - ay) < 6) {
          // Pointing (nearly) straight down/up, e.g. a port's insertion axis: a ringed dot.
          ctx.beginPath(); ctx.arc(ax, ay, 5, 0, Math.PI * 2); ctx.stroke();
          ctx.beginPath(); ctx.arc(ax, ay, 1.8, 0, Math.PI * 2); ctx.fill();
        } else {
          const angle = Math.atan2(by - ay, bx - ax);
          ctx.beginPath(); ctx.moveTo(ax, ay); ctx.lineTo(bx, by); ctx.stroke();
          ctx.beginPath(); ctx.moveTo(bx, by);
          ctx.lineTo(bx - 8 * Math.cos(angle - 0.4), by - 8 * Math.sin(angle - 0.4));
          ctx.lineTo(bx - 8 * Math.cos(angle + 0.4), by - 8 * Math.sin(angle + 0.4));
          ctx.closePath(); ctx.fill();
        }
        break;
      }
      case T.CUBE:
        polygon(ctx, boxFootprint(pose, [m.scale.x, m.scale.y, m.scale.z]));
        ctx.fillStyle = colour; ctx.fill();
        ctx.strokeStyle = rgba({ ...m.color, a: 1 }); ctx.lineWidth = 1; ctx.stroke();
        break;
      case T.SPHERE: case T.CYLINDER:
        ctx.fillStyle = colour;
        ctx.beginPath(); ctx.arc(px, py, Math.max(1, (Math.max(m.scale.x, m.scale.y) / 2) * view.s), 0, Math.PI * 2); ctx.fill();
        break;
      case T.LINE_STRIP: case T.LINE_LIST: {
        ctx.strokeStyle = colour; ctx.lineWidth = Math.max(1, m.scale.x * view.s);
        ctx.beginPath();
        m.points.forEach((p, i) => {
          const [sx, sy] = toScreen(transform(pose, p));
          if (i === 0 || (m.type === T.LINE_LIST && i % 2 === 0)) ctx.moveTo(sx, sy); else ctx.lineTo(sx, sy);
        });
        ctx.stroke();
        break;
      }
      case T.CUBE_LIST: case T.SPHERE_LIST: case T.POINTS: {
        // True size: each point is a dot of the marker's diameter (cable outline: 6 mm).
        const r = Math.max(0.75, (m.scale.x / 2) * view.s);
        m.points.forEach((p, i) => {
          const [sx, sy] = toScreen(transform(pose, p));
          ctx.fillStyle = m.colors && m.colors[i] ? rgba(m.colors[i]) : colour;
          ctx.beginPath(); ctx.arc(sx, sy, r, 0, Math.PI * 2); ctx.fill();
        });
        break;
      }
      case T.TEXT: {
        const lines = String(m.text || '').split('\n');
        // RViz labels are white (for a dark view): near-white text is drawn dark here.
        const light = 0.299 * m.color.r + 0.587 * m.color.g + 0.114 * m.color.b > 0.75;
        label(ctx, px + 6, py - 6 - 12 * (lines.length - 1), lines, light ? COLOURS.ink : rgba({ ...m.color, a: 1 }));
        hits.push({ sx: px, sy: py, lines: [...lines, `x ${fmt(pose.position.x)}  y ${fmt(pose.position.y)}  z ${fmt(pose.position.z)} m`] });
        return;
      }
      default:
        return;  // MESH_RESOURCE / TRIANGLE_LIST: not drawn from above
    }
    hits.push({ sx: px, sy: py, lines: [`${m.ns} ${m.id}`, `x ${fmt(pose.position.x)}  y ${fmt(pose.position.y)}  z ${fmt(pose.position.z)} m`] });
  }

  function drawPort(ctx, msg) {
    const [narrow, wide] = PORT_OPENINGS[msg.connector_type];
    polygon(ctx, boxFootprint(msg.pose, [narrow, wide, 0.001]));
    ctx.fillStyle = '#1a1a1a';
    ctx.fill();
    ctx.strokeStyle = PORT_COLOURS[msg.connector_type];
    ctx.lineWidth = 2;
    ctx.stroke();
    const [sx, sy] = toScreen(msg.pose.position);
    const crowded = tooClose(msg.pose.position);
    const blocked = crowded || isClosed(msg.pose.position);
    if (blocked) {   // closed, or next to a filled port (any port type may be chosen: a manual pair wins over the labels)
      const r = Math.max(8, 0.012 * view.s);
      ctx.fillStyle = '#d9c4a3b0';
      ctx.beginPath(); ctx.arc(sx, sy, r, 0, Math.PI * 2); ctx.fill();
      if (crowded) {
        ctx.strokeStyle = '#d62828'; ctx.lineWidth = 1.5; ctx.setLineDash([3, 3]);
        ctx.beginPath(); ctx.arc(sx, sy, r + 3, 0, Math.PI * 2); ctx.stroke();
        ctx.setLineDash([]);
      }
    }
    clickables.push({ sx, sy, kind: 'port', item: msg });
    const p = msg.pose.position;
    hits.push({ sx, sy, lines: [`${msg.connector_type} port`, `confidence ${Math.round(100 * msg.confidence)}%`,
      `x ${fmt(p.x)}  y ${fmt(p.y)}  z ${fmt(p.z)} m`,
      ...(crowded ? [`too close to a filled port (< ${Math.round(1000 * targets.clearance)} mm)`] : [])] });
  }

  const MATCH_M = 0.02;  // same port (mission port_match_distance)
  const near = (a, b) => Math.hypot(a.x - b.x, a.y - b.y) <= MATCH_M;
  const isClosed = (p) => (targets.closed || []).some((c) => near(c, p));
  // Within the mission's closed_port_clearance of a filled port: the gripper would hit its plug.
  const tooClose = (p) => !isClosed(p) && (targets.closed || []).some(
    (c) => Math.hypot(c.x - p.x, c.y - p.y) <= (targets.clearance || 0));

  // Closed ports (red cross), and the cable -> port choice: the mission's confirmed one
  // (solid) or this page's pick (dashed).
  function drawChoice(ctx) {
    for (const c of targets.closed || []) {
      const [sx, sy] = toScreen(c);
      const r = Math.max(9, 0.014 * view.s);
      ctx.strokeStyle = '#d62828'; ctx.lineWidth = 3.5; ctx.lineCap = 'round';
      ctx.beginPath(); ctx.moveTo(sx - r, sy - r); ctx.lineTo(sx + r, sy + r);
      ctx.moveTo(sx + r, sy - r); ctx.lineTo(sx - r, sy + r); ctx.stroke();
      ctx.lineCap = 'butt';
      hits.push({ sx, sy, lines: [`closed ${c.type} port`, c.source === 'inserted' ? 'plug inserted by the mission'
        : c.source === 'box used' ? 'this box takes one plug only (Reset all reopens it)'
        : 'cable head seen on it', `x ${fmt(c.x)}  y ${fmt(c.y)} m`] });
    }
    const draw = (cable, port, dashed) => {
      ctx.strokeStyle = '#1f5fbf'; ctx.lineWidth = 2.5;
      ctx.setLineDash(dashed ? [5, 4] : []);
      const ring = (p) => {
        const [sx, sy] = toScreen(p);
        ctx.beginPath(); ctx.arc(sx, sy, Math.max(12, 0.025 * view.s), 0, Math.PI * 2); ctx.stroke();
        return [sx, sy];
      };
      const a = cable && ring(cable);
      const b = port && ring(port);
      if (a && b) { ctx.beginPath(); ctx.moveTo(...a); ctx.lineTo(...b); ctx.stroke(); }
      ctx.setLineDash([]);
    };
    const s = targets.selection;
    if (s) draw(s.cable, s.port, false);
    if (pick.cable || pick.port) draw(pick.cable, pick.port, true);
  }

  // The bar above the legend: what is picked, what the mission has, and conflicts.
  function updateChoice() {
    const s = targets.selection;
    const describe = (c, p) => `${c ? `${c.type} cable (${fmt(c.x, 2)}, ${fmt(c.y, 2)})` : 'click a cable'} → `
      + `${p ? `port (${fmt(p.x, 2)}, ${fmt(p.y, 2)})` : 'click a port'}`;
    choice.dataset.tone = targets.conflict ? 'bad' : '';
    if (pick.cable || pick.port) {
      choiceText.textContent = (targets.conflict ? `Choose again: ${targets.conflict.message}. ` : '')
        + describe(pick.cable, pick.port) + (notice ? ` · ${notice}` : '');
    } else if (targets.conflict) {
      choiceText.textContent = `Mission stopped at ${targets.conflict.stage}: ${targets.conflict.message}. `
        + `Click ${targets.conflict.need === 'port' ? 'the cable and a new port' : 'a cable and a port'} to choose again.`;
    } else if (s) {
      choiceText.textContent = `Next cycle: ${describe(s.cable, s.port)}`;
    } else {
      choiceText.textContent = notice || 'Click a cable, then a port, to choose the pair (otherwise the mission picks).';
    }
    confirmChoice.hidden = !(pick.cable && pick.port);
    clearChoice.hidden = !(pick.cable || pick.port || s);
  }

  function clickAt(mx, my) {
    let best = null, bestD = 16;
    for (const c of clickables) {
      const d = Math.hypot(c.sx - mx, c.sy - my);
      if (d < bestD) { best = c; bestD = d; }
    }
    notice = '';
    if (!best) return;
    if (best.kind === 'cable') {
      const m = best.item;
      const p = m.grasp_pose.position;
      if (isClosed(p)) notice = 'that cable is plugged into a closed port';
      else {
        pick = { cable: { x: p.x, y: p.y, type: m.connector_type }, port: null };   // by position, never by id
      }
    } else {
      const m = best.item;
      const p = m.pose.position;
      if (!pick.cable) notice = 'click a cable first';
      else if (isClosed(p)) notice = 'that port is closed';
      else if (tooClose(p)) notice = 'that port is too close to a filled port';
      else {
        pick = { ...pick, port: { x: p.x, y: p.y, type: m.connector_type } };
        if (m.connector_type !== pick.cable.type) notice = `labels differ (${pick.cable.type} cable, ${m.connector_type} port): your choice is used as it is`;
      }
    }
    updateChoice();
    redraw();
  }

  // Sends the picked pair to the mission. Returns true when it was accepted.
  const sendChoice = async () => {
    const c = pick.cable, p = pick.port;
    confirmChoice.disabled = true;
    try {
      const reply = await ros.call('/mission/select', 'cablebot_interfaces/srv/SelectTarget', {
        cable_x: c.x, cable_y: c.y, cable_type: c.type, port_x: p.x, port_y: p.y, port_type: p.type, clear: false }, 10000);
      notice = reply.message;
      if (reply.success) pick = { cable: null, port: null };
      return !!reply.success;
    } catch (error) {
      notice = error.message;
      return false;
    } finally {
      confirmChoice.disabled = false;
      updateChoice(); redraw();
    }
  };
  confirmChoice.addEventListener('click', sendChoice);
  // A pair picked on the map but not confirmed must not be dropped silently when a mission
  // button is pressed: confirm it first, and do not start if it is refused or half made.
  if (session) {
    session.beforeStage = async () => {
      if (pick.cable && pick.port) {
        if (!(await sendChoice())) throw new Error(`The picked cable and port were not accepted: ${notice}. Clear the pick or choose again`);
      } else if (pick.cable) {
        throw new Error('A cable is picked on the map but no port: click a port, or Clear');
      }
    };
  }
  clearChoice.addEventListener('click', async () => {
    const hadPick = pick.cable || pick.port;
    pick = { cable: null, port: null };
    notice = '';
    if (!hadPick && targets.selection) {
      try {
        const reply = await ros.call('/mission/select', 'cablebot_interfaces/srv/SelectTarget', { clear: true }, 10000);
        notice = reply.message;
      } catch (error) { notice = error.message; }
    }
    updateChoice(); redraw();
  });
  updateChoice();

  function drawTarget(ctx, pose) {
    const [sx, sy] = toScreen(pose.position);
    ctx.strokeStyle = '#d9a440'; ctx.lineWidth = 1.5;
    ctx.setLineDash([3, 3]);
    ctx.beginPath(); ctx.arc(sx, sy, 9, 0, Math.PI * 2); ctx.stroke();
    ctx.setLineDash([]);
    ctx.beginPath(); ctx.moveTo(sx - 13, sy); ctx.lineTo(sx + 13, sy); ctx.moveTo(sx, sy - 13); ctx.lineTo(sx, sy + 13); ctx.stroke();
    hits.push({ sx, sy, lines: ['motion target', `x ${fmt(pose.position.x)}  y ${fmt(pose.position.y)}  z ${fmt(pose.position.z)} m`] });
  }

  function drawGripper(ctx, { pose, received }) {
    const stale = performance.now() / 1000 - received > TCP_STALE_S;
    const colour = stale ? COLOURS.gripperStale : COLOURS.gripper;
    const [sx, sy] = toScreen(pose.position);
    // Gripper heading: the TCP x axis seen from above (the plug tip points along -x).
    const [hx, hy] = toScreen(transform(pose, { x: -0.06, y: 0, z: 0 }));
    ctx.strokeStyle = colour; ctx.fillStyle = colour; ctx.lineWidth = 2.5;
    if (Math.hypot(hx - sx, hy - sy) > 4) { ctx.beginPath(); ctx.moveTo(sx, sy); ctx.lineTo(hx, hy); ctx.stroke(); }
    ctx.beginPath(); ctx.arc(sx, sy, 8, 0, Math.PI * 2); ctx.stroke();
    ctx.beginPath(); ctx.arc(sx, sy, 3, 0, Math.PI * 2); ctx.fill();
    const text = [`gripper z ${fmt(pose.position.z)} m${stale ? ' (stale)' : ''}`];
    label(ctx, sx + 12, sy + 4, text, colour);
    hits.push({ sx, sy, lines: ['gripper (TCP)', `x ${fmt(pose.position.x)}  y ${fmt(pose.position.y)}  z ${fmt(pose.position.z)} m`] });
  }

  function polygon(ctx, points) {
    ctx.beginPath();
    points.forEach((p, i) => { const [sx, sy] = toScreen(p); if (i) ctx.lineTo(sx, sy); else ctx.moveTo(sx, sy); });
    ctx.closePath();
  }

  // Labels that would overlap one already drawn this frame move down (then up) until free;
  // objects close together from above (port box and its ports) stay readable.
  function label(ctx, x, y, lines, colour) {
    ctx.font = '11px system-ui, -apple-system, sans-serif';
    const width = Math.max(...lines.map((line) => ctx.measureText(line).width));
    const height = 12 * lines.length;
    const overlaps = (top) => placed.some((r) => x < r.x + r.w && r.x < x + width && top - 10 < r.y + r.h && r.y < top - 10 + height);
    let top = y;
    for (let k = 1; k <= 8 && overlaps(top); k += 1) top = y + (k % 2 ? 1 : -1) * Math.ceil(k / 2) * (height + 2);
    placed.push({ x, y: top - 10, w: width, h: height });
    ctx.lineWidth = 3; ctx.strokeStyle = '#f5ecdcd0'; ctx.fillStyle = colour;
    lines.forEach((line, i) => { ctx.strokeText(line, x, top + 12 * i); ctx.fillText(line, x, top + 12 * i); });
  }

  // --- interaction: hover details, wheel zoom, drag pan, double-click / Fit -----------
  let drag = null;
  let press = null;   // where the pointer went down: little movement = a click, not a pan
  canvas.addEventListener('pointerdown', (e) => {
    drag = { x: e.clientX, y: e.clientY }; press = { x: e.clientX, y: e.clientY };
    canvas.setPointerCapture(e.pointerId);
  });
  canvas.addEventListener('pointerup', (e) => {
    drag = null;
    if (press && Math.hypot(e.clientX - press.x, e.clientY - press.y) < 4) {
      const rect = canvas.getBoundingClientRect();
      clickAt(e.clientX - rect.left, e.clientY - rect.top);
    }
    press = null;
  });
  canvas.addEventListener('pointermove', (e) => {
    const rect = canvas.getBoundingClientRect();
    const mx = e.clientX - rect.left, my = e.clientY - rect.top;
    if (drag) {
      view.ox += e.clientX - drag.x; view.oy += e.clientY - drag.y;
      drag = { x: e.clientX, y: e.clientY };
      userMoved = true; tip.hidden = true; redraw();
      return;
    }
    let best = null, bestD = 14;
    for (const hit of hits) {
      const d = Math.hypot(hit.sx - mx, hit.sy - my);
      if (d < bestD) { best = hit; bestD = d; }
    }
    if (!best) { tip.hidden = true; return; }
    tip.replaceChildren(...best.lines.map((line) => el('div', {}, line)));
    tip.style.left = `${mx + 14}px`; tip.style.top = `${my + 14}px`;
    tip.hidden = false;
  });
  canvas.addEventListener('pointerleave', () => { tip.hidden = true; });
  canvas.addEventListener('wheel', (e) => {
    e.preventDefault();
    const rect = canvas.getBoundingClientRect();
    const mx = e.clientX - rect.left, my = e.clientY - rect.top;
    const before = toWorld(mx, my);
    view.s = Math.min(4000, Math.max(80, view.s * Math.pow(1.0015, -e.deltaY)));
    view.ox = mx + before.y * view.s; view.oy = my + before.x * view.s;
    userMoved = true; redraw();
  }, { passive: false });
  const reset = () => { userMoved = false; fitView(); };
  canvas.addEventListener('dblclick', reset);
  fit.addEventListener('click', reset);
  new ResizeObserver(() => { if (!userMoved) fitView(); else redraw(); }).observe(canvas);
  document.addEventListener('visibilitychange', () => { if (!document.hidden) redraw(); });
}
