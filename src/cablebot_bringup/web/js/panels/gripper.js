// Gripper: Teensy OPEN/CLOSE/HOME commands, and the FSR telemetry (raw ADC) for bench tests.
import { LineChart } from '../chart.js';
import { Panel, Output, button, el, run } from '../panel.js';
import { resolveColours } from './force.js';

export function gripperControlPanel(ros) {
  const panel = new Panel({ id: 'gripper-control', title: 'Gripper commands' });
  const output = new Output();
  const command = (name) => async () => {
    const reply = await ros.call('/gripper/control', 'cablebot_interfaces/srv/GripperControl', { command: name }, 15000);
    const contact = reply.contact_checked ? ` (FSR contact: ${reply.force_contact_detected ? 'yes' : 'no'})` : '';
    if (!reply.success) throw new Error(reply.reason + contact);
    return reply.reason + contact;
  };
  const trigger = (name) => async () => {
    const reply = await ros.trigger(name);
    if (!reply.success) throw new Error(reply.message);
    return reply.message;
  };
  const buttons = ['OPEN', 'CLOSE', 'HOME'].map((name) => {
    const b = button(name[0] + name.slice(1).toLowerCase(), () => run(b, output, command(name)));
    return b;
  });
  const rearm = button('Rearm', () => run(rearm, output, trigger('/gripper/rearm')));
  const stop = button('Stop gripper', () => run(stop, output, trigger('/gripper/stop')), 'danger');
  const state = el('div', { class: 'kv' }, 'No /gripper_state yet');
  panel.body.append(el('div', { class: 'row' }, ...buttons, rearm, stop), output.element,
    el('p', { class: 'hint' }, 'Needs gripper_mode: serial and command_enabled: true. Success means the command '
      + 'window completed, not a measured grasp.'),
    el('h4', {}, 'Gripper state (action interface)'), state);
  ros.subscribe('/gripper_state', 'cablebot_interfaces/msg/GripperState', (m) => {
    state.textContent = `${m.fault ? 'FAULT ' : ''}width ${(m.jaw_width_m * 1000).toFixed(1)} mm, `
      + `object ${m.object_detected ? 'yes' : 'no'} – ${m.detail}`;
  });
  return panel;
}

export function fsrPanel(ros) {
  const panel = new Panel({ id: 'fsr', title: 'FSR telemetry' });
  const chart = new LineChart({ windowSeconds: 30, series: [{ name: 'raw ADC', colour: 'var(--series-1)' }] });
  resolveColours(chart);
  const peak = el('b', {}, '–');
  let peakValue = -Infinity;
  const flags = el('div', { class: 'flags' });
  const detail = el('p', { class: 'hint' });
  const reset = button('Reset peak', () => { peakValue = -Infinity; peak.textContent = '–'; });
  panel.body.append(chart.element, el('div', { class: 'row' }, el('span', {}, 'Peak raw ADC: ', peak), reset,
    button('Clear chart', () => chart.clear())), flags, detail);
  panel.onVisibility((visible) => { chart.visible = visible; });
  let last = 0;
  ros.subscribe('/gripper/telemetry', 'cablebot_interfaces/msg/GripperTelemetry', (m) => {
    last = performance.now();
    if (m.valid) {
      chart.push([m.force_raw_adc]);
      if (m.force_raw_adc > peakValue) { peakValue = m.force_raw_adc; peak.textContent = String(peakValue); }
    } else {
      chart.push([NaN]);
    }
    const badge = (on, label, tone) => el('span', { class: 'badge', 'data-tone': on ? tone : '' }, `${label}: ${on ? 'yes' : 'no'}`);
    flags.replaceChildren(
      badge(m.valid, 'valid', 'ok'), badge(m.fault, 'fault', 'bad'), badge(m.fsr_enabled, 'FSR', 'ok'),
      badge(m.actuator_enabled, 'moving', 'warn'), badge(m.force_contact_detected, 'contact', 'ok'),
      el('span', { class: 'badge' }, `${Number.isFinite(m.force_voltage_v) ? m.force_voltage_v.toFixed(3) : '–'} V`),
      el('span', { class: 'badge' }, `pulse ${m.commanded_pulse_us} µs`));
    detail.textContent = m.detail;
  }, { throttleMs: 50 });
  setInterval(() => {
    const live = performance.now() - last < 1500;
    panel.setStatus(live ? 'live' : 'no telemetry', live ? 'ok' : '');
  }, 1000);
  return panel;
}
