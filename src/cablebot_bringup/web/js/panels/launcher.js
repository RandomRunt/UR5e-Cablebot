// Robot session (launch_manager): compact Sim/Real controls for the page header, and a
// Session details panel (real-robot checks, process state, log tail) for the debug area.
import { Panel, Output, button, el, run } from '../panel.js';

const MODE_KEY = 'cablebot.dashboard.session.mode';

export function sessionControls(ros, session, container) {
  const radio = (value, label) => el('label', {},
    el('input', { type: 'radio', name: 'cablebot-session-mode', value }), el('span', {}, label));
  const modes = el('div', { class: 'segmented', title: 'Simulation: fake UR5e, rendered D435, mock gripper. '
    + 'Real: config/local/bringup.yaml' }, radio('sim', 'Sim'), radio('real', 'Real'));
  modes.querySelector(`input[value="${localStorage.getItem(MODE_KEY) || 'sim'}"]`).checked = true;
  const mode = () => modes.querySelector('input:checked').value;
  const speed = el('input', { type: 'number', min: '0.01', max: '1', step: '0.05', value: '0.2', class: 'speed',
    title: 'Real-robot velocity scale for free-space moves (default 0.2, at most 0.3)' });
  const message = el('span', { class: 'header-msg' });
  const output = { show(text, tone) { message.textContent = text; message.title = text; message.dataset.tone = tone; } };
  const showMode = () => {
    speed.hidden = mode() !== 'real';
    localStorage.setItem(MODE_KEY, mode());
  };
  modes.addEventListener('change', showMode);
  showMode();

  const start = button('Start', () => run(start, output, async () => {
    const real = mode() === 'real';
    if (real && !confirm('Start the REAL robot launch with execution enabled?\n\n'
      + 'The arm does not move until you run a mission stage.')) return 'Not started';
    const reply = await ros.call('/launcher/start', 'cablebot_interfaces/srv/StartSession',
      { mode: mode(), velocity_scale: real ? Number(speed.value) : 0 }, 120000);
    if (!reply.success) throw new Error(reply.message);
    return reply.message;
  }), 'primary small');
  const stop = button('Stop', () => run(stop, output, async () => {
    const reply = await ros.trigger('/launcher/stop', 30000);
    if (!reply.success) throw new Error(reply.message);
    return reply.message;
  }), 'small');
  const state = el('span', { class: 'badge' }, 'no session');
  container.append(modes, speed, start, stop, state, message);

  let lastSeen = 0;
  session.onChange((s) => {
    const st = s.status;
    if (!st) return;
    lastSeen = performance.now();
    const minutes = st.running ? Math.floor((Date.now() / 1000 - st.started) / 60) : 0;
    state.textContent = st.running ? `${st.mode} running · ${minutes} min`
      : st.exit_code ? `${st.mode} exited (${st.exit_code})` : 'no session';
    state.dataset.tone = st.running ? (st.mode === 'real' ? 'warn' : 'ok') : st.exit_code ? 'bad' : '';
    start.disabled = st.running;
    stop.disabled = !st.running;
    // While a session runs, the toggle shows its mode and cannot be changed.
    modes.querySelectorAll('input').forEach((input) => {
      input.disabled = st.running;
      if (st.running) input.checked = input.value === st.mode;
    });
    showMode();
  });
  setInterval(() => {
    if (performance.now() - lastSeen > 3000) {
      state.textContent = 'launcher offline';
      state.dataset.tone = 'bad';
    }
  }, 1000);
}

export function sessionDetailsPanel(ros, session) {
  const panel = new Panel({ id: 'session-details', title: 'Session details' });
  const output = new Output();
  const checkButton = button('Run real-robot checks', () => run(checkButton, output, async () => {
    const reply = await ros.trigger('/launcher/check_real', 90000);
    if (!reply.success) throw new Error(reply.message);
    return reply.message;
  }));
  const state = el('div', { class: 'flags' });
  const checks = el('ul', { class: 'checks' });
  const tail = el('pre', { class: 'tail' });
  panel.body.append(el('div', { class: 'row' }, checkButton), output.element, state, checks,
    el('h4', {}, 'Session log (last lines)'), tail);
  session.onChange((s) => {
    const st = s.status;
    if (!st) return;
    const badge = (text, tone = '') => el('span', { class: 'badge', 'data-tone': tone }, text);
    state.replaceChildren(
      badge(st.running ? `${st.mode} running` : st.mode ? `${st.mode} stopped` : 'no session', st.running ? 'ok' : ''),
      ...(st.pid ? [badge(`pid ${st.pid}`)] : []),
      ...(st.velocity_scale ? [badge(`velocity ${st.velocity_scale}`)] : []),
      ...(st.exit_code !== null && st.exit_code !== undefined ? [badge(`exit ${st.exit_code}`, st.exit_code ? 'bad' : '')] : []),
      ...(st.log ? [el('span', { class: 'badge', title: st.log }, st.log.split('/').pop())] : []),
      ...(st.real_config ? [el('span', { class: 'badge', title: 'Real-robot config' }, st.real_config)] : []));
    checks.replaceChildren(...(st.checks || []).map((c) =>
      el('li', { 'data-tone': c.ok ? 'ok' : 'bad' }, `${c.ok ? '✓' : '✗'} ${c.name}: ${c.detail}`)));
    tail.textContent = (st.log_tail || []).join('\n');
    panel.setStatus(st.running ? `${st.mode} running` : 'no session', st.running ? 'ok' : '');
  });
  return panel;
}
