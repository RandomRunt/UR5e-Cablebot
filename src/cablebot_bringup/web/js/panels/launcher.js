// Session: start/stop the simulation or the real robot launch (launch_manager), and the
// UR dashboard commands that scripts/cablebot.sh robot-* run.
import { Panel, Output, button, el, run } from '../panel.js';

export function launcherPanel(ros, session) {
  const panel = new Panel({ id: 'launcher', title: 'Robot session' });
  const output = new Output();
  const modeName = 'cablebot-session-mode';
  const radio = (value, label) => el('label', { class: 'choice' },
    el('input', { type: 'radio', name: modeName, value }), ` ${label}`);
  const modes = el('div', { class: 'row' }, radio('sim', 'Simulation (fake UR5e, rendered D435, mock gripper)'),
    radio('real', 'Real robot (config/local/bringup.yaml)'));
  const stored = localStorage.getItem('cablebot.dashboard.session.mode') || 'sim';
  modes.querySelector(`input[value="${stored}"]`).checked = true;
  const mode = () => modes.querySelector('input:checked').value;
  const speed = el('input', { type: 'number', min: '0.01', max: '1', step: '0.05', value: '0.1', class: 'speed' });
  const realOptions = el('div', { class: 'row' }, el('label', {}, 'Velocity scale ', speed));
  const checks = el('ul', { class: 'checks' });

  const showMode = () => {
    realOptions.hidden = mode() !== 'real';
    localStorage.setItem('cablebot.dashboard.session.mode', mode());
  };
  modes.addEventListener('change', showMode);
  showMode();

  const checkButton = button('Run real-robot checks', () => run(checkButton, output, async () => {
    const reply = await ros.trigger('/launcher/check_real', 90000);
    if (!reply.success) throw new Error(reply.message);
    return reply.message;
  }));
  realOptions.append(checkButton);

  const start = button('Start', () => run(start, output, async () => {
    const real = mode() === 'real';
    if (real && !confirm('Start the REAL robot launch with execution enabled?\n\n'
      + 'The arm does not move until you run a stage or Move home; each of those asks for RUN.')) return 'Not started';
    const reply = await ros.call('/launcher/start', 'cablebot_interfaces/srv/StartSession',
      { mode: mode(), velocity_scale: real ? Number(speed.value) : 0 }, 120000);
    if (!reply.success) throw new Error(reply.message);
    return reply.message;
  }), 'primary');
  const stop = button('Stop session', () => run(stop, output, async () => {
    const reply = await ros.trigger('/launcher/stop', 30000);
    if (!reply.success) throw new Error(reply.message);
    return reply.message;
  }), 'danger');

  const state = el('div', { class: 'flags' });
  const tail = el('pre', { class: 'tail' });
  panel.body.append(modes, realOptions, el('div', { class: 'row' }, start, stop), output.element, state, checks,
    el('details', { class: 'history' }, el('summary', {}, 'Session log (last lines)'), tail));

  let lastSeen = 0;
  session.onChange((s) => {
    const st = s.status;
    if (!st) return;
    lastSeen = performance.now();
    const minutes = st.running ? Math.floor((Date.now() / 1000 - st.started) / 60) : null;
    state.replaceChildren(
      el('span', { class: 'badge', 'data-tone': st.running ? (st.mode === 'real' ? 'warn' : 'ok') : '' },
        st.running ? `${st.mode} running` : st.mode ? `${st.mode} stopped` : 'no session'),
      ...(st.running ? [el('span', { class: 'badge' }, `${minutes} min`), el('span', { class: 'badge' }, `pid ${st.pid}`)] : []),
      ...(st.exit_code !== null && st.exit_code !== undefined
        ? [el('span', { class: 'badge', 'data-tone': st.exit_code === 0 ? '' : 'bad' }, `exit ${st.exit_code}`)] : []),
      ...(st.velocity_scale ? [el('span', { class: 'badge' }, `velocity ${st.velocity_scale}`)] : []),
      ...(st.log ? [el('span', { class: 'badge', title: st.log }, st.log.split('/').pop())] : []));
    checks.replaceChildren(...(st.checks || []).map((c) =>
      el('li', { 'data-tone': c.ok ? 'ok' : 'bad' }, `${c.ok ? '✓' : '✗'} ${c.name}: ${c.detail}`)));
    tail.textContent = (st.log_tail || []).join('\n');
    start.disabled = st.running;
    stop.disabled = !st.running;
    // While a session runs, the toggle shows its mode and cannot be changed.
    modes.querySelectorAll('input').forEach((input) => {
      input.disabled = st.running;
      if (st.running) input.checked = input.value === st.mode;
    });
    if (st.running) showMode();
    panel.setStatus(st.running ? `${st.mode} running` : 'stopped', st.running ? (st.mode === 'real' ? 'warn' : 'ok') : '');
  });
  setInterval(() => {
    if (performance.now() - lastSeen > 3000) panel.setStatus('launcher not running', 'bad');
  }, 1000);
  return panel;
}

export function urRobotPanel(ros, session) {
  const panel = new Panel({ id: 'ur-robot', title: 'UR robot (real only)' });
  const output = new Output();
  const sleep = (ms) => new Promise((resolve) => setTimeout(resolve, ms));
  const trigger = async (name) => {
    const reply = await ros.trigger(name, 15000);
    if (!reply.success) throw new Error(`${name}: ${reply.message}`);
    return reply.message;
  };
  const powerOn = button('Power on + release brakes', () => run(powerOn, output, async () => {
    if (!confirm('Power on the UR5e and release its brakes?')) return 'Not done';
    await trigger('/dashboard_client/close_safety_popup').catch(() => {});
    await trigger('/dashboard_client/power_on');
    await sleep(3000);
    return trigger('/dashboard_client/brake_release');
  }));
  const unlock = button('Unlock protective stop', () => run(unlock, output, async () => {
    if (!confirm('Clear the protective stop? Check what caused it first.')) return 'Not done';
    await trigger('/dashboard_client/close_safety_popup').catch(() => {});
    await trigger('/dashboard_client/unlock_protective_stop');
    await sleep(1000);
    return trigger('/io_and_status_controller/resend_robot_program');
  }));
  const resend = button('Resend program', () => run(resend, output, () => trigger('/io_and_status_controller/resend_robot_program')));
  const powerOff = button('Power off', () => run(powerOff, output, async () => {
    if (!confirm('Power off the UR5e?')) return 'Not done';
    return trigger('/dashboard_client/power_off');
  }), 'danger');
  const program = el('span', { class: 'badge' }, 'program: unknown');
  panel.body.append(el('div', { class: 'row' }, program), el('div', { class: 'row' }, powerOn, unlock, resend, powerOff),
    output.element, el('p', { class: 'hint' }, 'UR dashboard services from the real driver (pendant in Remote Control, '
      + 'headless_mode: true). The physical e-stop is the only guaranteed stop.'));
  session.onChange((s) => {
    const running = s.programRunning;
    program.textContent = `robot program: ${running === null ? 'unknown' : running ? 'running' : 'NOT running'}`;
    program.dataset.tone = running === null ? '' : running ? 'ok' : 'bad';
  });
  return panel;
}
