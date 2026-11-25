// Top-down workspace map: the vital-area background in place of RViz. Looking down on
// base_link (x up, away from the robot; y to the left). It draws what RViz showed, from the
// same sources: MoveIt planning-scene objects (polled), /cablebot/markers (detections with
// their confidence labels, cable outlines), /representative_path/targets, the motion target,
// and the gripper from /dashboard/tcp_pose (x-y marker, z as text). Redraws only on change.
import { config } from '../config.js';
import { el, fmt } from '../panel.js';

const MARKER_TOPICS = ['/cablebot/markers', '/representative_path/targets'];
const MAP_FRAMES = new Set(['', 'base_link', 'world']);  // world = base_link origin (workcell.yaml)
const SCENE_POLL_MS = 2000;
const TCP_STALE_S = 1.5;
const DEFAULT_BOUNDS = { xmin: -0.35, xmax: 1.05, ymin: -0.30, ymax: 0.75 };  // walls + reach
const REACH_M = 0.85;  // UR5e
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
export function workspaceView(ros, container, { avoid = [] } = {}) {
  const canvas = el('canvas', { class: 'workspace' });
  const tip = el('div', { class: 'map-tip', hidden: '' });
  const counts = el('span', {});
  const fit = el('button', { class: 'btn small', type: 'button', title: 'Fit the workspace (or double-click the map)' }, 'Fit');
  const rviz = el('a', { class: 'btn small', href: `${config.novncUrl}/vnc.html?autoconnect=true&resize=scale`,
    target: '_blank', rel: 'noopener', title: 'Only with web.launch rviz_view:=true' }, 'RViz');
  const legend = el('div', { class: 'map-legend' }, el('span', {}, 'Top-down · grid 0.1 m'), counts, fit, rviz);
  container.append(canvas, tip, legend);

  const markers = new Map();  // "topic|ns|id" -> { m, expires }
  let scene = [];             // [{ id, polygon, colour, area }]
  let tcp = null;             // { pose, received }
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
        markers.set(key, { m, expires: life > 0 ? now + life : Infinity });
      }
      redraw();
    }, { queueLength: 20 });
  }
  ros.subscribe('/dashboard/tcp_pose', 'geometry_msgs/msg/PoseStamped', (msg) => {
    tcp = { pose: msg.pose, received: performance.now() / 1000 };
    redraw();
  });
  ros.subscribe('/motion/target_pose', 'geometry_msgs/msg/PoseStamped', (msg) => {
    if (MAP_FRAMES.has(msg.header.frame_id)) { target = msg.pose; redraw(); }
  });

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

  // Expire markers (their lifetime) and grey out a stale gripper position.
  setInterval(() => {
    const now = performance.now() / 1000;
    let changed = false;
    for (const [key, entry] of markers) if (entry.expires < now) { markers.delete(key); changed = true; }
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
    ctx.fillStyle = '#1b1e23';
    ctx.fillRect(0, 0, w, h);
    hits = [];
    placed = [];
    drawGrid(ctx, w, h);
    drawScene(ctx);
    drawRobotBase(ctx);
    for (const { m } of markers.values()) drawMarker(ctx, m);
    if (target) drawTarget(ctx, target);
    if (tcp) drawGripper(ctx, tcp);
    const live = [...markers.values()].filter((e) => e.m.type === T.TEXT).length;
    counts.textContent = `scene ${scene.length} · labels ${live}${otherFrames ? ` · ${otherFrames} skipped (other frame)` : ''}`;
  }

  function drawGrid(ctx, w, h) {
    const tl = toWorld(0, 0), br = toWorld(w, h);
    const step = view.s * 0.1 < 12 ? 0.5 : 0.1;
    ctx.lineWidth = 1;
    for (let x = Math.floor(br.x / step) * step; x <= tl.x; x += step) {
      const major = Math.abs(x / 0.5 - Math.round(x / 0.5)) < 1e-6;
      ctx.strokeStyle = major ? '#ffffff26' : '#ffffff10';
      const [, sy] = toScreen({ x, y: 0 });
      ctx.beginPath(); ctx.moveTo(0, sy); ctx.lineTo(w, sy); ctx.stroke();
    }
    for (let y = Math.floor(br.y / step) * step; y <= tl.y; y += step) {
      const major = Math.abs(y / 0.5 - Math.round(y / 0.5)) < 1e-6;
      ctx.strokeStyle = major ? '#ffffff26' : '#ffffff10';
      const [sx] = toScreen({ x: 0, y });
      ctx.beginPath(); ctx.moveTo(sx, 0); ctx.lineTo(sx, h); ctx.stroke();
    }
    // Reach circle around the base.
    const [bx, by] = toScreen({ x: 0, y: 0 });
    ctx.strokeStyle = '#ffffff22';
    ctx.setLineDash([4, 4]);
    ctx.beginPath(); ctx.arc(bx, by, REACH_M * view.s, 0, Math.PI * 2); ctx.stroke();
    ctx.setLineDash([]);
  }

  function drawScene(ctx) {
    for (const object of scene) {
      const wall = /wall|ceiling/i.test(object.id);
      const c = object.colour || (wall ? { r: 0.85, g: 0.25, b: 0.25, a: 0.25 }
        : object.id === 'table' ? { r: 0.5, g: 0.5, b: 0.5, a: 0.25 } : { r: 0.3, g: 0.7, b: 0.4, a: 0.45 });
      polygon(ctx, object.polygon);
      ctx.fillStyle = rgba(c, object.id === 'table' ? 0.6 : 1);
      ctx.fill();
      ctx.strokeStyle = rgba({ ...c, a: 0.9 });
      ctx.lineWidth = 1;
      ctx.stroke();
      const cx = object.polygon.reduce((a, p) => a + p.x, 0) / object.polygon.length;
      const cy = object.polygon.reduce((a, p) => a + p.y, 0) / object.polygon.length;
      const [sx, sy] = toScreen({ x: cx, y: cy });
      hits.push({ sx, sy, lines: [`scene: ${object.id}`, `centre ${fmt(cx)}, ${fmt(cy)} m`, `top z ${fmt(object.top)} m`] });
    }
  }

  function drawRobotBase(ctx) {
    const [sx, sy] = toScreen({ x: 0, y: 0 });
    ctx.fillStyle = '#9aa3b2';
    ctx.beginPath(); ctx.arc(sx, sy, Math.max(6, 0.075 * view.s), 0, Math.PI * 2); ctx.fill();
    // Axes: x (red) up, y (green) left.
    const arrow = (dx, dy, colour) => {
      const [ex, ey] = toScreen({ x: dx, y: dy });
      ctx.strokeStyle = colour; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.moveTo(sx, sy); ctx.lineTo(ex, ey); ctx.stroke();
    };
    arrow(0.15, 0, '#e05050'); arrow(0, 0.15, '#50c060');
    label(ctx, sx + 8, sy + 14, ['base_link'], '#c9ced8');
  }

  function drawMarker(ctx, m) {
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
        ctx.beginPath(); ctx.arc(px, py, Math.max(2.5, (Math.max(m.scale.x, m.scale.y) / 2) * view.s), 0, Math.PI * 2); ctx.fill();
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
        const r = Math.max(1.5, (m.scale.x / 2) * view.s);
        m.points.forEach((p, i) => {
          const [sx, sy] = toScreen(transform(pose, p));
          ctx.fillStyle = m.colors && m.colors[i] ? rgba(m.colors[i]) : colour;
          ctx.fillRect(sx - r, sy - r, 2 * r, 2 * r);
        });
        break;
      }
      case T.TEXT: {
        const lines = String(m.text || '').split('\n');
        label(ctx, px + 6, py - 6 - 12 * (lines.length - 1), lines, rgba({ ...m.color, a: 1 }));
        hits.push({ sx: px, sy: py, lines: [...lines, `x ${fmt(pose.position.x)}  y ${fmt(pose.position.y)}  z ${fmt(pose.position.z)} m`] });
        return;
      }
      default:
        return;  // MESH_RESOURCE / TRIANGLE_LIST: not drawn from above
    }
    hits.push({ sx: px, sy: py, lines: [`${m.ns} ${m.id}`, `x ${fmt(pose.position.x)}  y ${fmt(pose.position.y)}  z ${fmt(pose.position.z)} m`] });
  }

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
    const colour = stale ? '#8a8f99' : '#ff8c1a';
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
    ctx.lineWidth = 3; ctx.strokeStyle = '#000000b0'; ctx.fillStyle = colour;
    lines.forEach((line, i) => { ctx.strokeText(line, x, top + 12 * i); ctx.fillText(line, x, top + 12 * i); });
  }

  // --- interaction: hover details, wheel zoom, drag pan, double-click / Fit -----------
  let drag = null;
  canvas.addEventListener('pointerdown', (e) => { drag = { x: e.clientX, y: e.clientY }; canvas.setPointerCapture(e.pointerId); });
  canvas.addEventListener('pointerup', () => { drag = null; });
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
