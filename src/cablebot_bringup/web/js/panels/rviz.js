// The real RViz window, shown through noVNC from the virtual display that web.launch.py
// starts. The viewer only loads while the panel is visible.
import { config } from '../config.js';
import { Panel, button, el } from '../panel.js';

export function rvizPanel() {
  const panel = new Panel({ id: 'rviz', title: 'RViz', size: 'wide' });
  const url = `${config.novncUrl}/vnc.html?autoconnect=true&resize=scale&reconnect=true&reconnect_delay=2000`;
  const frame = el('iframe', { class: 'rviz', title: 'RViz (noVNC)' });
  const hint = el('p', { class: 'hint' },
    `RViz appears here when the robot launch runs on the virtual display: start `,
    el('code', {}, `DISPLAY=${config.rvizDisplay} scripts/cablebot.sh sim-mission`),
    ` (or pickup / sim-run / real-run) after `, el('code', {}, 'scripts/cablebot.sh web'),
    '. Click into the view to use the mouse in RViz.');
  const reload = button('Reconnect', () => { frame.src = 'about:blank'; setTimeout(() => { frame.src = url; }, 100); });
  const open = el('a', { class: 'btn', href: url, target: '_blank', rel: 'noopener' }, 'Open in new tab');
  panel.body.append(el('div', { class: 'row' }, reload, open), frame, hint);
  panel.onVisibility((visible) => {
    const want = visible ? url : 'about:blank';
    if (frame.getAttribute('src') !== want) frame.src = want;
  });
  return panel;
}
