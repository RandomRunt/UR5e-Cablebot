// Mission control: stage progress from /task_status; stepping, one cable or all cables through
// /mission/next (each call already retries a failed stage, see stage_retries).
// Resets: /mission/next_cable is the automatic one between cables (closed ports kept),
// Continue (/mission/continue) resumes after a failure or stop with closed ports kept, and
// Reset all (/mission/reset) is the manual one: the workspace is reset by hand, every port opens.
import { MISSION_STEPS } from '../config.js';
import { Panel, Output, button, el, run } from '../panel.js';

export function missionPanel(ros, session) {
  const panel = new Panel({ id: 'mission', title: 'Mission control' });
  const output = new Output();
  const log = el('ol', { class: 'mission-log' });
  const stages = el('ol', { class: 'stages' },
    ...MISSION_STEPS.map((name) => el('li', { 'data-stage': name }, name.replace(/_/g, ' '))));
  const flags = el('div', { class: 'flags' });
  let running = false;
  let status = null;

  const note = (text, tone = '') => {
    log.prepend(el('li', { 'data-tone': tone }, `${new Date().toLocaleTimeString()}  ${text}`));
    while (log.children.length > 50) log.lastChild.remove();
  };

  const next = async () => {
    if (session.beforeStage) await session.beforeStage();
    await session.checkRealRobot((text) => note(text));
    const reply = await ros.call('/mission/next', 'std_srvs/srv/Trigger', {});
    note(reply.message, reply.success ? 'ok' : 'bad');
    if (!reply.success) throw new Error(reply.message);
    return reply.message;
  };

  const trigger = async (name, timeout) => {
    const reply = await ros.trigger(name, timeout);
    note(reply.message, reply.success ? 'ok' : 'bad');
    if (!reply.success) throw new Error(reply.message);
    return reply.message;
  };
  const finished = (message) => message.startsWith('complete') || message.endsWith('next=complete');
  // Stages until the current cable is finished; a finished cable first moves on to the next one.
  const oneCable = async () => {
    if (status && status.next === 'complete') await trigger('/mission/next_cable');
    while (running) {
      const message = await next();
      if (finished(message)) return message;
    }
    return 'Run stopped after the current stage';
  };
  const runLoop = (all) => async () => {
    if (!confirm(`Run ${all ? 'every cable' : 'this cable'} without stopping? Keep a hand on the e-stop.`)) return 'Not started';
    running = true;
    stopButton.classList.add('attention');
    try {
      let message = await oneCable();
      while (all && running && !message.includes('all cables done')) message = await oneCable();
      return message;
    } finally {
      running = false;
      stopButton.classList.remove('attention');
    }
  };

  const nextButton = button('Next stage', () => run(nextButton, output, next));
  const oneButton = button('Insert one cable', () => run(oneButton, output, runLoop(false)), 'primary');
  const allButton = button('Insert all cables', () => run(allButton, output, runLoop(true)), 'primary');
  const continueButton = button('Continue', () => run(continueButton, output, () => trigger('/mission/continue', 30000)));
  continueButton.title = 'After a failure or stop: keep the filled ports and start the next cable from home. '
    + 'First remove any plug left in the gripper or half inserted.';
  continueButton.hidden = true;
  const resetButton = button('Reset all', () => run(resetButton, output, async () => {
    if (!confirm('Reset everything, including the filled ports? Only after the workspace has been reset by hand '
      + '(plugs pulled out).')) return 'Not reset';
    return trigger('/mission/reset', 30000);
  }));
  resetButton.title = 'Manual reset: forgets the filled ports and the choice (workspace reset by hand)';
  const homeButton = button('Home', () => run(homeButton, output, async () => {
    await session.checkRealRobot((text) => note(text));
    return trigger('/mission/home', 240000);
  }));
  homeButton.title = 'Open the gripper and move to home now, outside the stages. A cable in progress is '
    + 'abandoned: the next run starts again from the scan. Press Stop first if a stage is running.';
  const stopButton = button('Stop', () => run(stopButton, output, async () => {
    running = false;
    const reply = await ros.trigger('/mission/stop');
    note(reply.message, 'bad');
    return reply.message;
  }), 'danger');

  panel.body.append(
    el('div', { class: 'row' }, nextButton, oneButton, allButton),
    el('div', { class: 'row' }, homeButton, continueButton, resetButton, stopButton),
    flags, stages, output.element,
    el('details', { class: 'history' }, el('summary', {}, 'Stage results'), log));

  ros.subscribe('/task_status', 'std_msgs/msg/String', (msg) => {
    try { status = JSON.parse(msg.data); } catch { return; }
    const index = MISSION_STEPS.indexOf(status.next);
    stages.querySelectorAll('li').forEach((item, i) => {
      const done = status.next === 'complete' || (index >= 0 && i < index);
      item.dataset.state = done ? 'done' : i === index ? (status.failed ? 'failed' : status.busy ? 'active' : 'next') : '';
    });
    continueButton.hidden = !(status.failed || status.stopped);
    flags.replaceChildren(
      el('span', { class: 'badge', 'data-tone': status.failed ? 'bad' : 'ok' }, status.failed ? 'FAILED – continue or reset' : 'OK'),
      ...(status.cable ? [el('span', { class: 'badge', 'data-tone': status.all_done ? 'ok' : '' },
        status.all_done ? `all done, ${status.inserted} inserted` : `cable ${status.cable}, ${status.inserted} inserted`)] : []),
      el('span', { class: 'badge', 'data-tone': status.busy ? 'warn' : '' }, status.busy ? 'busy' : 'idle'),
      ...(status.stopped ? [el('span', { class: 'badge', 'data-tone': 'bad' }, 'stopped')] : []),
      // The mission stopped because a re-check disagreed with the chosen cable/port.
      ...(status.choice ? [el('span', { class: 'badge', 'data-tone': 'warn', title: status.choice.message },
        `choose ${status.choice.need === 'port' ? 'a port' : 'a cable and port'} on the map`)] : []),
      el('span', { class: 'badge' }, `next: ${status.next}`));
    panel.setStatus(status.failed ? 'failed' : status.busy ? 'running' : status.next, status.failed ? 'bad' : status.busy ? 'warn' : '');
  });
  return panel;
}
