// Latest perception results in base_link, with their age (stale rows are dimmed).
import { Panel, el, fmt, yawDeg } from '../panel.js';

const STALE_S = 2.0;

export function detectionsPanel(ros) {
  const panel = new Panel({ id: 'detections', title: 'Detections (base_link)' });
  const rows = new Map();  // key -> { received, cells }
  const tbody = el('tbody');
  panel.body.append(el('table', { class: 'data' },
    el('thead', {}, el('tr', {}, ...['object', 'type', 'x', 'y', 'z', 'yaw°', 'conf', 'age']
      .map((h) => el('th', {}, h)))), tbody));

  // values: [type, x, y, z, yaw, conf, note]; the note is shown on hover.
  const update = (key, values) => {
    let row = rows.get(key);
    if (!row) {
      const tr = el('tr');
      tr.dataset.key = key;
      row = { tr, received: 0 };
      rows.set(key, row);
      tbody.append(tr);
      [...tbody.children].sort((a, b) => a.dataset.key.localeCompare(b.dataset.key)).forEach((r) => tbody.append(r));
    }
    row.received = performance.now() / 1000;
    const note = values[values.length - 1];
    row.tr.title = note;
    row.tr.replaceChildren(...[key, ...values.slice(0, -1), ''].map((v) => el('td', {}, v)));
  };

  const pose = (p, q) => [fmt(p.x), fmt(p.y), fmt(p.z), fmt(yawDeg(q), 1)];

  ros.subscribe('/cable_pose', 'cablebot_interfaces/msg/ConnectorDetection', (m) => update(
    m.connector_id, [m.connector_type, ...pose(m.grasp_pose.position, m.grasp_pose.orientation),
      fmt(m.confidence, 2), m.orientation_resolved ? 'direction ok' : 'no direction']), { throttleMs: 200, queueLength: 5 });
  ros.subscribe('/port_box_pose', 'cablebot_interfaces/msg/BoxDetection', (m) => update(
    'port box', ['', ...pose(m.pose.position, m.pose.orientation), fmt(m.confidence, 2),
      `${fmt(m.length * 1000, 0)} × ${fmt(m.width * 1000, 0)} mm`]), { throttleMs: 200 });
  ros.subscribe('/port_pose', 'cablebot_interfaces/msg/PortDetection', (m) => update(
    `port ${m.connector_type}`, [m.connector_type, ...pose(m.pose.position, m.pose.orientation),
      fmt(m.confidence, 2), m.port_id]), { throttleMs: 200, queueLength: 5 });

  setInterval(() => {
    const now = performance.now() / 1000;
    let fresh = 0;
    for (const row of rows.values()) {
      const age = now - row.received;
      row.tr.lastChild.textContent = `${age.toFixed(1)} s`;
      row.tr.classList.toggle('stale', age > STALE_S);
      if (age <= STALE_S) fresh += 1;
    }
    panel.setStatus(rows.size ? `${fresh} live` : 'nothing yet', fresh ? 'ok' : '');
  }, 500);
  return panel;
}
