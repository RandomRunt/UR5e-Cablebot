"""One serial reader routes unsolicited telemetry and matching transaction replies."""
import json
import os
import select
import threading
import time


class SerialTransport:
    def __init__(self, fd, on_telemetry):
        self.fd = fd
        self.on_telemetry = on_telemetry
        self.closed = threading.Event()
        self.condition = threading.Condition()
        self.write_lock = threading.Lock()
        self.sequence = 0
        self.pending = None
        self.reply = None
        self.error = None
        self.thread = threading.Thread(target=self._read, daemon=True)
        self.thread.start()

    def send(self, value):
        data = (json.dumps(value, allow_nan=False) + '\n').encode()
        with self.write_lock:
            deadline = time.monotonic() + 0.5
            while data:
                remaining = deadline - time.monotonic()
                if remaining <= 0 or not select.select([], [self.fd], [], remaining)[1]:
                    raise RuntimeError('Serial write timeout')
                try:
                    count = os.write(self.fd, data)
                except BlockingIOError:
                    continue
                if count <= 0:
                    raise RuntimeError('Serial write failed')
                data = data[count:]

    def select_sensor_mode(self, enabled, timeout):
        """Select firmware FSR sampling policy without arming or actuating the servo."""
        if type(enabled) is not bool:
            raise ValueError('use_fsr must be boolean')
        reply = self.request(dict(cmd='SET_SENSOR_MODE', use_fsr=enabled), timeout)
        if (reply.get('ok') is not True or reply.get('completed') is not True
                or reply.get('sensor_mode_selected') is not True
                or reply.get('fsr_enabled') is not enabled):
            raise RuntimeError('Sensor-mode selection failed; updated firmware required: ' + str(reply))
        return reply

    def stop(self):
        # Reserved ID 0: never mistaken for an in-flight MOVE/SERVO reply.
        self.send(dict(cmd='STOP', id=0))

    def request(self, command, timeout, canceled=lambda: False):
        with self.condition:
            if self.error:
                raise RuntimeError(self.error)
            if self.pending is not None:
                raise RuntimeError('Serial transaction already active')
            self.sequence += 1
            command_id = self.sequence
            self.pending, self.reply = command_id, None
        try:
            self.send(dict(command, id=command_id))
            deadline = time.monotonic() + timeout
            with self.condition:
                while self.reply is None:
                    if canceled():
                        raise InterruptedError('Gripper command canceled')
                    if self.error:
                        raise RuntimeError(self.error)
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        raise RuntimeError('Teensy response timeout')
                    self.condition.wait(min(remaining, 0.02))
                return self.reply
        finally:
            with self.condition:
                self.pending, self.reply = None, None

    def _read(self):
        buffer = b''
        try:
            while not self.closed.is_set():
                if not select.select([self.fd], [], [], 0.05)[0]:
                    continue
                chunk = os.read(self.fd, 4096)
                if not chunk:
                    raise RuntimeError('Teensy serial disconnected')
                buffer += chunk
                if len(buffer) > 8192:
                    raise RuntimeError('Serial receive buffer overflow')
                while b'\n' in buffer:
                    line, buffer = buffer.split(b'\n', 1)
                    try:
                        data = json.loads(line)
                    except (ValueError, UnicodeDecodeError):
                        continue
                    if not isinstance(data, dict):
                        continue
                    if data.get('event') == 'telemetry':
                        self.on_telemetry(data)
                    elif type(data.get('id')) is int:
                        with self.condition:
                            if data['id'] == self.pending and self.reply is None:
                                self.reply = data
                                self.condition.notify_all()
        except Exception as ex:
            with self.condition:
                self.error = str(ex)
                self.condition.notify_all()

    def close(self):
        self.closed.set()
        self.thread.join(timeout=1.0)
