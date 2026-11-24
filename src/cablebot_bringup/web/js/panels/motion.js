// Arm commands through the existing motion endpoint. Execution is still gated by the
// motion_controller's execution_enabled / scene_ready parameters.
import { Panel, Output, button, el, fmt, run, yawDeg } from '../panel.js';

export function motionPanel(ros, session) {
  const panel = new Panel({ id: 'motion', title: 'Arm motion' });
  const output = new Output();
  const target = el('div', { class: 'kv' }, 'No motion target yet');

  const home = (execute) => async () => {
    if (execute) {
      if (session.isSim && !confirm('Move the arm to HOME now?')) return 'Not moved';
      session.confirmRealMotion(`The UR5e will move to HOME at ${session.velocityText}. Speed slider low, area clear.`);
    }
    const reply = await ros.call('/motion/named', 'cablebot_interfaces/srv/MoveToNamed', { name: 'home', execute });
    if (!reply.success) throw new Error(reply.reason);
    return reply.reason;
  };
  const trigger = (name) => async () => {
    const reply = await ros.trigger(name);
    if (!reply.success) throw new Error(reply.message);
    return reply.message;
  };

  const planHome = button('Plan home', () => run(planHome, output, home(false)));
  const moveHome = button('Move home', () => run(moveHome, output, home(true)), 'primary');
  const rearm = button('Rearm motion', () => run(rearm, output, trigger('/motion/rearm')));
  const stop = button('Stop arm', () => run(stop, output, trigger('/motion/stop')), 'danger');
  panel.body.append(el('div', { class: 'row' }, planHome, moveHome, rearm, stop), output.element,
    el('h4', {}, 'Last motion target'), target);

  ros.subscribe('/motion/target_pose', 'geometry_msgs/msg/PoseStamped', (m) => {
    const p = m.pose.position;
    target.textContent = `x ${fmt(p.x)}  y ${fmt(p.y)}  z ${fmt(p.z)} m   yaw ${fmt(yawDeg(m.pose.orientation), 1)}°  (${m.header.frame_id})`;
  });
  return panel;
}
