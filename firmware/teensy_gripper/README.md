# Teensy servo gripper + INA219

Reference Arduino sketch for Teensy 4.1. ROS sends `OPEN`, `CLOSE`, `HOME`, `STOP`
and `REARM` over USB serial. The Teensy owns pulse positions, electrical limits
and command timing. You can replace this sketch with your own Arduino code while
keeping the JSON contract below. No new ROS package is needed.

## Wiring

| Connection | Wiring |
| --- | --- |
| Servo signal (orange/yellow) | Teensy pin 6 |
| INA219 SDA / SCL | Teensy pins 18 / 19 (`Wire`) |
| INA219 VCC / GND | Teensy 3.3 V / common GND |
| INA219 VIN+ | External servo PSU positive |
| INA219 VIN− | Servo red positive wire |
| Servo brown/black | External servo PSU negative |
| Common ground | Servo PSU negative, Teensy GND, INA219 GND |

Power path: **external PSU + → INA219 VIN+ → shunt → VIN− → servo +**.
The servo is powered by the external supply, not Teensy 3.3 V. INA219 VCC is its
logic supply, separate from VIN+/VIN−. Use 3.3 V I²C pull-ups for Teensy 4.1.
Verify the INA219 breakout shunt/current rating and external PSU against the
actual servo current, including stalls, before powering the mechanism.

The user identified a SunFounder 20 kg servo. SunFounder's SF3218MG product page
lists a positional 270° servo and 4.8–7.2 V operation; confirm the exact label
before using those specifications. A rated torque is not a calibrated gripping
force or a current limit. This sketch deliberately supplies no guessed open,
close or home positions.

## Build and configure

Use Arduino IDE with Teensy board support, **Teensy 4.1**, **USB Type: Serial**,
and **ArduinoJson 7**. `Servo` and `Wire` come with Teensy support. Open
`teensy_gripper.ino`; keep both headers alongside it. The sketch reads INA219
registers directly, so no Adafruit INA219 dependency is required.

In `gripper_config.h`:

1. Verify `INA_ADDRESS` (provisional default `0x40`) and `SHUNT_OHMS` (provisional
   `0.1`, often marked R100). Check against a known electrical load; then set
   `SHUNT_VERIFIED=true`.
2. Determine safe pulse bounds and the mechanism's `OPEN_PULSE_US`,
   `CLOSE_PULSE_US`, `HOME_PULSE_US`. Limits must stay within the implementation's
   outer 500–2500 µs envelope; that envelope is not a recommended sweep.
3. Set supply bounds and `MAX_CURRENT_A` from measured operation and component
   ratings. Choose `COMMAND_MS` (20–2000 ms), shorter than the host timeout.
4. Set `ACTUATION_ENABLED=true` only after the above. Upload the sketch manually.

Defaults permit telemetry but refuse actuation. There is no boot homing/motion.
Before shunt verification, telemetry explicitly says the current/power scaling is
provisional (`shunt_verified=false`); `valid` means the register read/range check
succeeded, not that calibration was measured.

The Teensy samples every 50 ms and sends telemetry every 100 ms. Current is signed
shunt voltage / configured resistance; power is **load-side bus voltage × current**.
The code checks I²C read failure, conversion-ready, overflow/shunt saturation,
voltage limits and absolute current limits. Limit/sensor failures latch a fault.
This is software protection at the sampling rate, not an electrical protection
circuit or validated hard real-time cutoff; Wire transactions and servo mechanics
still require real-board testing. Brief current peaks may be missed.

## USB JSON contract

One JSON object per newline, USB serial at nominal 115200 baud. IDs are unsigned
integers; ROS reserves ID 0 for asynchronous STOP. Do not print free-form debug
text into this stream. Telemetry and replies may interleave.

```json
{"cmd":"OPEN","id":1}
{"id":1,"ok":true,"completed":true,"reason":"Command window complete; jaw position/grip unmeasured"}
{"cmd":"CLOSE","id":2}
{"cmd":"HOME","id":3}
{"cmd":"STOP","id":0}
{"cmd":"REARM","id":4}
{"id":4,"ok":false,"completed":false,"error":"Configuration/sensor/limits not ready"}
```

Only one command runs at once. Send completion after the command window ends;
`ok:true` without `completed:true` is insufficient for the ROS high-level service.
Telemetry is sent while idle and moving, not only after a command:

```json
{"event":"telemetry","mcu_time_ms":1234,"valid":true,"shunt_verified":true,"actuator_enabled":false,"fault":false,"bus_voltage_v":6.0,"shunt_voltage_mv":20.0,"current_a":0.2,"power_w":1.2,"commanded_pulse_us":1500,"detail":"Example only"}
```

The sample numbers are illustrative. Invalid electrical values are JSON `null`.
`commanded_pulse_us` is a command, never measured servo angle or jaw width.
`actuator_enabled` means the PWM signal is attached; it does not report PSU state.

`STOP` detaches the servo signal and latches a stop, interrupting an active
command. Disconnecting USB while active, malformed/overlong input and sensor/limit
faults also detach. After inspection, `REARM` clears a fault only with a valid
configuration and healthy electrical readings. Completed commands also detach
after the configured duration. **Detaching PWM does not disconnect external power
or guarantee the physical behaviour of the servo.** No continuous holding force
is guaranteed; do not use these timed commands for autonomous carry.

`HOME` commands a configured reference pulse; there is no limit switch/encoder,
so it is not measured homing. `CLOSE` completion/current rise is not proof of grip.
The sketch explicitly rejects the legacy `MOVE` jaw-width command: it cannot
supply measured width or confirmed retention with the currently described sensors.

## ROS bench use (no robot/cameras needed)

Build the workspace, stop duplicate serial owners, then in terminal 1:

```bash
scripts/cablebot.sh gripper-serial \
  -p serial_device:=/dev/ttyACM0 -p command_enabled:=true
```

In terminal 2, view idle readings before commanding anything:

```bash
scripts/cablebot.sh gripper-telemetry
# After configuring/flashing the MCU and inspecting the mechanism:
scripts/cablebot.sh gripper-rearm
scripts/cablebot.sh gripper-open
scripts/cablebot.sh gripper-close
scripts/cablebot.sh gripper-home
scripts/cablebot.sh gripper-stop
```

Prefer `/dev/serial/by-id/...` over an unstable tty name. `command_enabled` defaults
to false and gates OPEN/CLOSE/HOME; STOP remains available in serial mode.
`/gripper/control` is `cablebot_interfaces/srv/GripperControl`;
`/gripper/stop` and `/gripper/rearm` use `std_srvs/srv/Trigger`.
STOP service success means the host sent a request; it does not await a physical
stop acknowledgement. `/gripper/telemetry` uses `GripperTelemetry` and reports
stale readings as invalid/faulted (host receipt timestamp). Mock/disabled modes do
not invent INA219 measurements. Use an external recorder if collecting gripper
bench data alone; the normal camera recorder preflight still requires cameras.

The existing `/gripper_command` action and `grip WIDTH EFFORT` command retain their
measured-width/grip contract. They are not mapped to these high-level commands.
The current mission therefore cannot complete a real pickup with this reference
firmware. Add measured position/retention evidence and a validated grasp/holding
policy before integrating autonomous pickup; an INA219 alone cannot distinguish
an object from a jam or end stop.

## Checks and outstanding validation

```bash
/usr/bin/python3 tests/test_gripper_transport.py
/usr/bin/python3 tests/test_gripper_firmware_policy.py  # native policy only
source scripts/env.sh
/usr/bin/python3 tests/test_gripper_serial.py           # PTY, no Teensy
```

Native policy/PTY checks do not compile the entire sketch for Teensy or validate
wiring, current accuracy, pulse positions, timing, grip or motor behaviour.

Sources: [PJRC Servo](https://www.pjrc.com/teensy/td_libs_Servo.html),
[PJRC I²C pin assignment](https://www.pjrc.com/teensy/td_libs_Wire.html),
[TI INA219 register/scaling reference](https://www.ti.com/lit/ds/symlink/ina219.pdf),
[SunFounder SF3218MG](https://www.sunfounder.com/products/20kg-high-torque-servo).
