// Which robot session is running (from /launcher/status), and whether the real UR5e's
// robot program is running (checked before mission stages; no typed confirmation).
export class Session {
  constructor(ros) {
    this.ros = ros;
    this.status = null;
    this.programRunning = null;  // UR driver: robot program running (real robot only)
    this.listeners = new Set();
    ros.subscribe('/launcher/status', 'std_msgs/msg/String', (msg) => {
      try { this.status = JSON.parse(msg.data); } catch { return; }
      this.emit();
    });
    ros.subscribe('/io_and_status_controller/robot_program_running', 'std_msgs/msg/Bool', (msg) => {
      this.programRunning = msg.data;
      this.emit();
    });
  }

  onChange(callback) {
    this.listeners.add(callback);
    callback(this);
  }

  emit() {
    for (const callback of this.listeners) callback(this);
  }

  // A simulation started from this page; anything else (real session, or a launch started
  // in a terminal) is treated as real.
  get isSim() {
    return !!(this.status && this.status.running && this.status.mode === 'sim');
  }

  // Before a mission stage on the real robot: when the robot program is reported not running
  // (motion would be refused), send it again, as the mission does between retries. Only in
  // safety mode NORMAL or REDUCED: a protective or emergency stop is never worked around.
  // Throws when the program is still not running.
  async checkRealRobot(note = () => {}) {
    if (this.isSim || this.programRunning !== false) return;
    let mode = null;
    try {
      const reply = await this.ros.call('/dashboard_client/get_safety_mode', 'ur_dashboard_msgs/srv/GetSafetyMode', {}, 8000);
      mode = reply.safety_mode ? reply.safety_mode.mode : null;
      if (mode !== 1 && mode !== 2) {
        throw new Error(`The UR robot program is not running and the robot is in ${reply.answer || `safety mode ${mode}`}: `
          + 'check the robot, unlock it (scripts/cablebot.sh robot-unlock), then try again');
      }
    } catch (error) {
      if (mode !== null) throw error;
      throw new Error(`The UR robot program is not running and the robot state could not be read (${error.message})`);
    }
    note('Robot program not running (safety mode normal): sending it again');
    try { await this.ros.trigger('/io_and_status_controller/resend_robot_program', 15000); } catch { /* judged below */ }
    const end = Date.now() + 10000;
    while (this.programRunning !== true && Date.now() < end) await new Promise((r) => setTimeout(r, 200));
    if (this.programRunning !== true) {
      throw new Error('The UR robot program is still not running after sending it again: is the robot powered on with '
        + 'the brakes released and the pendant in Remote Control? (scripts/cablebot.sh robot-on, then robot-program)');
    }
    note('Robot program running again');
  }
}
