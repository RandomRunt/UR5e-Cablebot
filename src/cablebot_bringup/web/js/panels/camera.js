// One camera stream from web_video_server; the topic can be switched. The stream is
// only open while the panel is visible.
import { CAMERA_TOPICS, config } from '../config.js';
import { Panel, el } from '../panel.js';

export function cameraPanel({ id, title, topic }) {
  const panel = new Panel({ id, title });
  const stored = localStorage.getItem(`cablebot.dashboard.camera.${id}`);
  let current = stored || topic;
  const select = el('select', {}, ...[...new Set([...CAMERA_TOPICS, current])]
    .map((t) => el('option', { value: t }, t)));
  select.value = current;
  const image = el('img', { class: 'camera', alt: '' });
  const message = el('p', { class: 'hint' });
  const source = () => `${config.videoUrl}/stream?topic=${encodeURIComponent(current)}&type=mjpeg&quality=70`;
  let visible = false;
  const refresh = () => {
    // Removing src closes the MJPEG connection, so hidden panels use no bandwidth.
    if (visible) image.src = source(); else image.removeAttribute('src');
    message.textContent = '';
  };
  image.addEventListener('error', () => {
    if (visible) message.textContent = `No stream for ${current} (is web_video_server running and the topic published?)`;
  });
  select.addEventListener('change', () => {
    current = select.value;
    localStorage.setItem(`cablebot.dashboard.camera.${id}`, current);
    refresh();
  });
  panel.body.append(el('div', { class: 'row' }, select), image, message);
  panel.onVisibility((v) => { visible = v; refresh(); });
  return panel;
}
