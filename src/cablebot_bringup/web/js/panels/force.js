// UR5e wrist force (tool0_controller frame) used by the force-guarded grasp and insertion.
import { LineChart } from '../chart.js';
import { Panel, button, el } from '../panel.js';

const TOPIC = '/force_torque_sensor_broadcaster/wrench';

export function forcePanel(ros) {
  const panel = new Panel({ id: 'force', title: 'Wrist force' });
  const chart = new LineChart({
    unit: ' N', windowSeconds: 20,
    series: [{ name: 'Fx', colour: 'var(--series-1)' }, { name: 'Fy', colour: 'var(--series-2)' },
      { name: 'Fz', colour: 'var(--series-3)' }],
  });
  resolveColours(chart);
  panel.body.append(chart.element,
    el('div', { class: 'row' }, button('Clear', () => chart.clear())),
    el('p', { class: 'hint' }, `${TOPIC}. Fake hardware publishes NaN here, so the chart stays empty in simulation `
      + 'unless the rendered camera stand-in is running.'));
  panel.onVisibility((visible) => { chart.visible = visible; });
  let last = 0;
  ros.subscribe(TOPIC, 'geometry_msgs/msg/WrenchStamped', (m) => {
    const f = m.wrench.force;
    // Fake hardware publishes NaN on this topic alongside the sim stand-in; skip it like the mission does.
    if (![f.x, f.y, f.z].every(Number.isFinite)) return;
    chart.push([f.x, f.y, f.z]);
    last = performance.now();
  }, { throttleMs: 50 });
  setInterval(() => panel.setStatus(performance.now() - last < 1000 ? 'live' : 'no data', performance.now() - last < 1000 ? 'ok' : ''), 1000);
  return panel;
}

// Canvas strokes need concrete colours, not CSS variables.
export function resolveColours(chart) {
  const style = getComputedStyle(document.documentElement);
  for (const s of chart.series) {
    const match = /^var\((--[\w-]+)\)$/.exec(s.colour);
    if (match) s.colour = style.getPropertyValue(match[1]).trim() || '#888';
  }
  chart.legend.querySelectorAll('i').forEach((swatch, i) => { swatch.style.background = chart.series[i].colour; });
}
