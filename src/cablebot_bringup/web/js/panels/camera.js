// One camera stream from web_video_server; the topic is picked in the panel header. The
// stream is only open while the panel is visible.
import { CAMERA_TOPICS, config } from '../config.js';
import { Panel, el } from '../panel.js';

export function cameraPanel({ id, title, topic }) {
  const panel = new Panel({ id, title });
  const stored = localStorage.getItem(`cablebot.dashboard.camera.${id}`);
  let current = stored || topic;
  const select = el('select', { class: 'topic', title: 'Image topic' }, ...[...new Set([...CAMERA_TOPICS, current])]
    .map((t) => el('option', { value: t }, t)));
  select.value = current;
  panel.element.querySelector('.panel-status').before(select);
  const image = el('img', { class: 'camera', alt: '' });
  const message = el('p', { class: 'hint camera-msg' });
  // web_video_server does not URL-decode the topic (%2F would name another topic). sensor_data
  // QoS also receives best-effort camera topics (the D435), and reliable ones as well.
  // 480x360 at quality 50: the panels are small, and full-size streams cost encode and decode CPU.
  const source = () => `${config.videoUrl}/stream?topic=${current}&type=mjpeg&width=480&height=360&quality=50&qos_profile=sensor_data`;
  let visible = false;
  const refresh = () => {
    // Removing src closes the MJPEG connection, so hidden panels use no bandwidth.
    if (visible) image.src = source(); else image.removeAttribute('src');
    message.textContent = '';
  };
  image.addEventListener('error', () => {
    image.classList.add('no-stream');
    if (visible) message.textContent = `No stream for ${current}`;
  });
  image.addEventListener('load', () => image.classList.remove('no-stream'));
  select.addEventListener('change', () => {
    current = select.value;
    localStorage.setItem(`cablebot.dashboard.camera.${id}`, current);
    refresh();
  });
  panel.body.append(image, message);
  panel.onVisibility((v) => { visible = v; refresh(); });
  return panel;
}
