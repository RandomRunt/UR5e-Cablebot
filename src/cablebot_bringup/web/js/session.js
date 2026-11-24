// Which robot session is running (from /launcher/status), and the typed RUN
// confirmation used before real arm motion, as in real-run.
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

  // Only a simulation started from this page skips the RUN confirmations; anything
  // else (real session, or a launch started in a terminal) is treated as real.
  get isSim() {
    return !!(this.status && this.status.running && this.status.mode === 'sim');
  }

  get velocityText() {
    const v = this.status && this.status.running && this.status.velocity_scale;
    return v ? `velocity scale ${v}` : 'the configured velocity scale';
  }

  // Throws unless the operator types RUN. No-op for a page-started simulation.
  confirmRealMotion(text) {
    if (this.isSim) return;
    if (this.programRunning === false) {
      throw new Error('The UR robot program is not running: use Resend program (Session → UR robot) first');
    }
    const answer = window.prompt(`REAL ROBOT\n\n${text}\n\nHand on the e-stop. Type RUN to continue:`);
    if (answer !== 'RUN') throw new Error('Not confirmed; nothing was commanded');
  }
}
