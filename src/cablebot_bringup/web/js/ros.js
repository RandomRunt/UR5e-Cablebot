// Thin wrapper over roslib: reconnects automatically and restores subscriptions,
// and turns service calls into promises. All ROS access in the dashboard goes here.
const RECONNECT_MS = 2000;

export class RosConnection {
  constructor(url) {
    this.url = url;
    this.connected = false;
    this.listeners = new Set();
    this.subscriptions = new Set();
    this.connect();
  }

  connect() {
    this.ros = new ROSLIB.Ros({ url: this.url });
    this.ros.on('connection', () => {
      this.connected = true;
      for (const sub of this.subscriptions) this.attach(sub);
      this.emit();
    });
    this.ros.on('close', () => {
      const was = this.connected;
      this.connected = false;
      for (const sub of this.subscriptions) sub.topic = null;
      if (was) this.emit();
      setTimeout(() => this.connect(), RECONNECT_MS);
    });
    this.ros.on('error', () => {});  // 'close' follows and handles the retry
  }

  onStatus(callback) {
    this.listeners.add(callback);
    callback(this.connected);
  }

  emit() {
    for (const callback of this.listeners) callback(this.connected);
  }

  // Returns an unsubscribe function. throttleMs limits the rate rosbridge sends at.
  subscribe(name, type, callback, { throttleMs = 0, queueLength = 1 } = {}) {
    const sub = { name, type, callback, throttleMs, queueLength, topic: null };
    this.subscriptions.add(sub);
    if (this.connected) this.attach(sub);
    return () => {
      this.subscriptions.delete(sub);
      if (sub.topic) sub.topic.unsubscribe();
    };
  }

  attach(sub) {
    sub.topic = new ROSLIB.Topic({
      ros: this.ros, name: sub.name, messageType: sub.type,
      throttle_rate: sub.throttleMs, queue_length: sub.queueLength,
    });
    sub.topic.subscribe(sub.callback);
  }

  // Resolves with the response; rejects when disconnected, on a call error or timeout.
  call(name, type, request = {}, timeoutMs = 0) {
    if (!this.connected) return Promise.reject(new Error('Not connected to rosbridge'));
    const service = new ROSLIB.Service({ ros: this.ros, name, serviceType: type });
    return new Promise((resolve, reject) => {
      let timer = null;
      if (timeoutMs > 0) timer = setTimeout(() => reject(new Error(`${name} timed out`)), timeoutMs);
      service.callService(new ROSLIB.ServiceRequest(request),
        (response) => { clearTimeout(timer); resolve(response); },
        (error) => { clearTimeout(timer); reject(new Error(`${name}: ${error}`)); });
    });
  }

  trigger(name, timeoutMs = 10000) {
    return this.call(name, 'std_srvs/srv/Trigger', {}, timeoutMs);
  }
}
