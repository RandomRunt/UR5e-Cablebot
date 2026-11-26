// Which robot session is running (from /launcher/status), and whether the real UR5e's
// robot program is running (checked before mission stages; no typed confirmation).
export class Session {
  constructor(ros) {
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

  // Throws when the real robot reports its program is not running (motion would be refused).
  checkRealRobot() {
    if (!this.isSim && this.programRunning === false) {
      throw new Error('The UR robot program is not running: start it from the pendant first');
    }
  }
}
