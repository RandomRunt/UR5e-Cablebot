// Mission control: stage progress from /task_status, stepping and run-to-end through
// /mission/next (each call already retries a failed stage, see stage_retries).
import { MISSION_STEPS } from '../config.js';
import { Panel, Output, button, el, fmt, run } from '../panel.js';

// Real robot: typed RUN before HOME and again after the scan (before the pick), as real-run.
function gate(session, stage, latest) {
  const at = (m, pose) => (m ? `(${fmt(pose.position.x)}, ${fmt(pose.position.y)}, ${fmt(pose.position.z)}) m` : 'not seen');
  if (stage === 'home') {
    session.confirmRealMotion(`The UR5e will move to HOME at ${session.velocityText}. Speed slider low, area clear.`);
  } else if (stage === 'move_cable') {
    session.confirmRealMotion('Check these against the real cable and box, and in RViz:\n'
      + `  cable grasp: ${at(latest.cable, latest.cable && latest.cable.grasp_pose)}\n`
      + `  port box: ${at(latest.box, latest.box && latest.box.pose)}\n`
      + 'Next: the pick and insertion, with no more stops when using Run to end.');
  } else if (!stage) {
    session.confirmRealMotion('Mission state unknown: the next stage may move the arm.');
  }
}

export function missionPanel(ros, session) {
  const panel = new Panel({ id: 'mission', title: 'Mission control' });
  const output = new Output();
  const log = el('ol', { class: 'mission-log' });
  const stages = el('ol', { class: 'stages' },
    ...MISSION_STEPS.map((name) => el('li', { 'data-stage': name }, name.replace(/_/g, ' '))));
  const flags = el('div', { class: 'flags' });
  let running = false;
  let status = null;
  const latest = { cable: null, box: null };
  ros.subscribe('/cable_pose', 'cablebot_interfaces/msg/ConnectorDetection', (m) => { latest.cable = m; }, { throttleMs: 200 });
  ros.subscribe('/port_box_pose', 'cablebot_interfaces/msg/BoxDetection', (m) => { latest.box = m; }, { throttleMs: 200 });

  const note = (text, tone = '') => {
    log.prepend(el('li', { 'data-tone': tone }, `${new Date().toLocaleTimeString()}  ${text}`));
    while (log.children.length > 50) log.lastChild.remove();
  };

  const next = async () => {
    gate(session, status && status.next, latest);
    const reply = await ros.call('/mission/next', 'std_srvs/srv/Trigger', {});
    note(reply.message, reply.success ? 'ok' : 'bad');
    if (!reply.success) throw new Error(reply.message);
    return reply.message;
  };

  const nextButton = button('Next stage', () => run(nextButton, output, next));
  const runButton = button('Run to end', () => run(runButton, output, async () => {
    if (!confirm('Run every remaining stage without stopping? Keep a hand on the e-stop.')) return 'Not started';
    running = true;
    stopButton.classList.add('attention');
    try {
      while (running) {
        const message = await next();
        if (message.startsWith('complete') || message.endsWith('next=complete')) {
          return message;
        }
      }
      return 'Run stopped after the current stage';
    } finally {
      running = false;
      stopButton.classList.remove('attention');
    }
  }), 'primary');
  const resetButton = button('Reset', () => run(resetButton, output, async () => {
    const reply = await ros.trigger('/mission/reset', 30000);
    note(reply.message, reply.success ? 'ok' : 'bad');
    if (!reply.success) throw new Error(reply.message);
    return reply.message;
  }));
  const stopButton = button('Stop mission', () => run(stopButton, output, async () => {
    running = false;
    const reply = await ros.trigger('/mission/stop');
    note(reply.message, 'bad');
    return reply.message;
  }), 'danger');

  panel.body.append(
    el('div', { class: 'row' }, nextButton, runButton, resetButton, stopButton),
    flags, stages, output.element,
    el('details', { class: 'history' }, el('summary', {}, 'Stage results'), log));

  ros.subscribe('/task_status', 'std_msgs/msg/String', (msg) => {
    try { status = JSON.parse(msg.data); } catch { return; }
    const index = MISSION_STEPS.indexOf(status.next);
    stages.querySelectorAll('li').forEach((item, i) => {
      const done = status.next === 'complete' || (index >= 0 && i < index);
      item.dataset.state = done ? 'done' : i === index ? (status.failed ? 'failed' : status.busy ? 'active' : 'next') : '';
    });
    flags.replaceChildren(
      el('span', { class: 'badge', 'data-tone': status.failed ? 'bad' : 'ok' }, status.failed ? 'FAILED – reset required' : 'OK'),
      el('span', { class: 'badge', 'data-tone': status.busy ? 'warn' : '' }, status.busy ? 'busy' : 'idle'),
      ...(status.stopped ? [el('span', { class: 'badge', 'data-tone': 'bad' }, 'stopped')] : []),
      el('span', { class: 'badge' }, `next: ${status.next}`));
    panel.setStatus(status.failed ? 'failed' : status.busy ? 'running' : status.next, status.failed ? 'bad' : status.busy ? 'warn' : '');
  });
  return panel;
}
