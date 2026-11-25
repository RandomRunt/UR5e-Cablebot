// The real RViz window, shown through noVNC from the virtual display that web.launch.py
// starts. It fills the vital area as the background; the overlays sit on top of it.
import { config } from '../config.js';
import { button, el } from '../panel.js';

export function rvizLayer(container) {
  const url = `${config.novncUrl}/vnc.html?autoconnect=true&resize=scale&reconnect=true&reconnect_delay=2000`;
  const frame = el('iframe', { class: 'rviz', title: 'RViz (noVNC)', src: url });
  const reload = button('Reconnect', () => { frame.src = 'about:blank'; setTimeout(() => { frame.src = url; }, 100); }, 'small');
  const open = el('a', { class: 'btn small', href: url, target: '_blank', rel: 'noopener' }, 'Open in tab');
  const controls = el('div', { class: 'rviz-controls', title: 'RViz shows once a session runs on the '
    + `virtual display ${config.rvizDisplay} (sessions started from the header do this)` },
  el('span', {}, 'RViz'), reload, open);
  container.append(frame, controls);
}
