// /rosout tail with level and text filters.
import { Panel, button, el } from '../panel.js';

const LEVELS = { 10: 'DEBUG', 20: 'INFO', 30: 'WARN', 40: 'ERROR', 50: 'FATAL' };
const MAX_LINES = 500;

export function logPanel(ros) {
  const panel = new Panel({ id: 'log', title: 'ROS log', size: 'wide' });
  const level = el('select', {}, ...Object.entries(LEVELS).map(([v, n]) => el('option', { value: v }, `${n}+`)));
  level.value = '20';
  const filter = el('input', { type: 'search', placeholder: 'Filter node or text' });
  let paused = false;
  const pause = button('Pause', () => { paused = !paused; pause.textContent = paused ? 'Resume' : 'Pause'; });
  const lines = el('div', { class: 'log' });
  const apply = () => {
    const minimum = Number(level.value);
    const text = filter.value.toLowerCase();
    for (const line of lines.children) {
      line.hidden = Number(line.dataset.level) < minimum || (text && !line.textContent.toLowerCase().includes(text));
    }
  };
  level.addEventListener('change', apply);
  filter.addEventListener('input', apply);
  panel.body.append(el('div', { class: 'row' }, level, filter, pause, button('Clear', () => lines.replaceChildren())), lines);

  let warnings = 0;
  ros.subscribe('/rosout', 'rcl_interfaces/msg/Log', (m) => {
    if (m.level >= 30) panel.setStatus(`${++warnings} warn/error`, 'warn');
    if (paused) return;
    const time = new Date((m.stamp.sec + m.stamp.nanosec * 1e-9) * 1000).toLocaleTimeString();
    const line = el('div', { class: 'line', 'data-level': m.level },
      el('span', { class: 'time' }, time), el('span', { class: 'level' }, LEVELS[m.level] || m.level),
      el('span', { class: 'node' }, m.name), el('span', { class: 'msg' }, m.msg));
    const atBottom = lines.scrollHeight - lines.scrollTop - lines.clientHeight < 30;
    lines.append(line);
    while (lines.children.length > MAX_LINES) lines.firstChild.remove();
    const minimum = Number(level.value);
    const text = filter.value.toLowerCase();
    line.hidden = m.level < minimum || (text && !line.textContent.toLowerCase().includes(text));
    if (atBottom) lines.scrollTop = lines.scrollHeight;
  }, { queueLength: 50 });
  return panel;
}
