# Teensy servo gripper + INA219

Reference Arduino sketch for Teensy 4.1. ROS sends `OPEN`, `CLOSE`, `HOME`, `STOP`
and `REARM` over USB serial. ROS supplies OPEN/CLOSE target angles; the Teensy owns calibrated pulse mapping,
travel/electrical limits and command timing. HOME is fixed at `HOME_ANGLE_DEG` (150 degrees, assumed 0 mm). You can replace this sketch with your own Arduino code while
keeping the JSON contract below. No new ROS package is needed. Optional current-based
contact detection is available for CLOSE, separately from verified cable retention.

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
close pulse calibration. Angle defaults are provisional command coordinates.

## Build and configure

Use Arduino IDE with Teensy board support, **Teensy 4.1**, **USB Type: Serial**,
and **ArduinoJson 7**. `Servo` and `Wire` come with Teensy support. Open
`teensy_gripper.ino`; keep both headers alongside it. The sketch reads INA219
registers directly, so no Adafruit INA219 dependency is required.

In `gripper_config.h`:

1. Verify `INA_ADDRESS` (provisional default `0x40`) and `SHUNT_OHMS` (provisional
   `0.1`, often marked R100). Check against a known electrical load; then set
   `SHUNT_VERIFIED=true`.
2. Determine calibrated `MIN_PULSE_US` / `MAX_PULSE_US` and the corresponding
   `SERVO_MIN_ANGLE_DEG` / `SERVO_MAX_ANGLE_DEG` for the exact servo.
   Pulses must stay within the implementation's outer 500–2500 µs envelope;
   that envelope is not a recommended sweep. Set `MIN_GRIPPER_ANGLE_DEG` /
   `MAX_GRIPPER_ANGLE_DEG` to the mechanism's safe travel within that servo range.
   OPEN/CLOSE targets now come from the serial `angle_deg` field, selected by ROS
   `open_angle_deg` / `close_angle_deg` parameters. Firmware rejects missing,
   nonnumeric, nonfinite and out-of-bounds targets. The fixed `HOME_ANGLE_DEG=150`
   assumes fully closed; the firmware travel bounds must include it.
   Pulse conversion uses the calibrated servo range, not the narrower gripper
   travel. For a 270° servo, 90° is not the midpoint of its electrical travel.
3. Set supply bounds and `MAX_CURRENT_A` from measured operation and component
   ratings. Choose `COMMAND_MS` (20–2000 ms), shorter than the host timeout.
4. Set `ACTUATION_ENABLED=true` only after the above. Upload the sketch manually.

### Open-loop option (without INA219)

Select the mode in ROS, using the **same flashed firmware**:

```bash
# Sensor monitoring/protection (sensor must be connected and working):
scripts/cablebot.sh gripper-serial \
  -p use_ina219:=true -p command_enabled:=true

# Open-loop motion (INA219 can be connected OR absent):
scripts/cablebot.sh gripper-serial \
  -p use_ina219:=false -p require_current_contact:=false -p command_enabled:=true
```

ROS sends `SET_SENSOR_MODE` at serial startup and requires an explicit matching
acknowledgement. `use_ina219` defaults to true and is read-only while the node is
running; stop/restart the node to change it. Integrated bringup reads it from
`gripper_controller.ros__parameters.use_ina219` in central YAML.

Firmware boots with no selected mode: it performs no INA219 initialisation or
reads and allows no servo motion. Selecting false skips I2C entirely, even if the
board is present. Selecting true initialises the INA219 and requires healthy
readings for motion; missing/failing sensors do not trigger an automatic fallback.
Runtime selection does not change compiled pulse/travel, shunt or electrical
limits. Those still require calibration and upload, and firmware
`ACTUATION_ENABLED=true` is required for either motion mode.

Mode selection is rejected during a command. When idle it detaches PWM, clears
contact history and disarms motion, without clearing an existing fault. Inspect
and explicitly send `gripper-rearm` before moving. USB disconnect clears the
selection/arming state. An old sketch that does not acknowledge the mode cannot
be used with this host; flash this updated sketch once before switching modes
from ROS. Later mode changes need only a node restart.

Open-loop mode automatically disables current-contact detection even if
`CURRENT_CONTACT_ENABLED=true` was compiled. ROS refuses the incompatible
combination `use_ina219=false` and `require_current_contact=true`. Sensor mode,
selected-state and electrical readings are exposed in `/gripper/telemetry`.

Telemetry continues at the normal interval with `valid=false`, null electrical
values, `shunt_verified=false` and an explicit OPEN LOOP detail. That is intentional
absence of measurements, not stale communication. A disconnected serial link
still triggers the host watchdog. This mode provides timed open-loop closure,
not confirmed gripping or guaranteed holding during carry; it does not enable the
mission's measured-width action. HOME commands the assumed 150° closed reference.

The breakout's fitted shunt is the resistor used by this code; do **not** add a
second shunt. Check its marking/specification (`R100` means 0.1 ohm) and rating,
then set `SHUNT_OHMS` accordingly when INA219 mode is enabled. Different breakouts
can use different resistances or power ratings.

Defaults permit telemetry but refuse actuation. After calibration and explicit
`ACTUATION_ENABLED=true`, `HOME_ON_STARTUP=true` commands 150° once after host
sensor selection, explicit REARM and readiness checks. This startup motion is controlled by firmware,
independently of ROS's `command_enabled` service gate. Set `HOME_ON_STARTUP=false`
to require an explicit HOME command instead. A valid explicit OPEN/CLOSE/HOME
supersedes pending startup homing; STOP cancels it. Commands during an active
startup home receive Busy; wait at least `COMMAND_MS` before a bench command.
Startup completion uses unsolicited ID 0, ignored by host transactions. Homing is
an open-loop reference command and detaches PWM when its timed window ends.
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
integers; ID 0 is reserved for asynchronous STOP and startup-home completion. Do not print free-form debug
text into this stream. Telemetry and replies may interleave.

```json
{"cmd":"SET_SENSOR_MODE","use_ina219":true,"id":10}
{"id":10,"ok":true,"completed":true,"sensor_mode_selected":true,"ina219_enabled":true}
{"cmd":"REARM","id":11}
{"cmd":"OPEN","angle_deg":145.0,"id":1}
{"id":1,"ok":true,"completed":true,"reason":"Command window complete; jaw position/grip unmeasured"}
{"cmd":"CLOSE","angle_deg":35.0,"id":2}
{"cmd":"HOME","id":3}
{"cmd":"STOP","id":0}
{"cmd":"REARM","id":4}
{"id":4,"ok":false,"completed":false,"error":"Configuration/sensor/limits not ready"}
```

Every new USB session must first select `SET_SENSOR_MODE` and explicitly REARM
before movement. The selection acknowledgement reports the selected mode, not
calibration or successful physical I2C measurements. OPEN/CLOSE require `angle_deg`. HOME omits it and always targets `HOME_ANGLE_DEG`; supplying
an angle with HOME is rejected. Old angle-free OPEN/CLOSE senders must be updated
alongside this firmware. Only one command runs at once. Send completion after the command window ends;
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
configuration and, when INA219 is enabled, fresh healthy electrical readings. Completed commands also detach
after the configured duration, unless `HOLD_SIGNAL_AFTER_COMMAND=true`, which keeps the last position driven until the next command, STOP, fault or USB disconnect. **Detaching PWM does not disconnect external power
or guarantee the physical behaviour of the servo.** No continuous holding force
is guaranteed; do not use these timed commands for autonomous carry.

`HOME` commands the pulse corresponding to `HOME_ANGLE_DEG`; there is no limit switch/encoder,
so it is not measured homing. `CLOSE` completion/current rise is not proof of grip.
The sketch explicitly rejects the legacy `MOVE` jaw-width command: it cannot
supply measured width or confirmed retention with the currently described sensors.

## ROS bench use (no robot/cameras needed)

Build the workspace, stop duplicate serial owners, then in terminal 1:

```bash
scripts/cablebot.sh gripper-serial \
  -p serial_device:=/dev/ttyACM0 -p command_enabled:=true \
  -p open_angle_deg:=145.0 -p close_angle_deg:=35.0
```

The angles above are examples; set them for your measured mechanism. Integrated
bringup reads `gripper_controller.ros__parameters.open_angle_deg` and
`close_angle_deg` from the central YAML. They default to about 58.3/150.0, derived from the hardcoded 32 mm/0 mm widths in `gripper_geometry.py`.
You can also change them without reflashing; the next command uses the new value:

```bash
ros2 param set /gripper_controller open_angle_deg 145.0
ros2 param set /gripper_controller close_angle_deg 35.0
```

In terminal 2, inspect readings, REARM, then wait for any startup homing window
to finish before commanding the gripper:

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

## Current-based contact detection for CLOSE

This opt-in bench feature detects **sustained electrical load**, not a confirmed
cable or retained grip. It does not satisfy the mission's measured-width/object
contract and does not set `/gripper_state.object_detected`.

1. Leave `CURRENT_CONTACT_ENABLED=false` while collecting the labelled current
   trials in the [calibration guide](../CURRENT_CALIBRATION.md). Review the raw
   current traces after motor startup. Choose a threshold above normal empty
   closing load and below the load consistently observed during cable contact.
   If those ranges overlap, current alone cannot provide a useful distinction.
   Do not use the overcurrent cutoff candidate as your contact threshold.
2. Configure verified shunt/servo calibration and electrical limits,
   then `CONTACT_CURRENT_A` to your measured threshold; launch ROS with `use_ina219=true`. It must be positive and
   strictly below `MAX_CURRENT_A`. Set `CURRENT_CONTACT_ENABLED=true` and upload.
   No threshold is guessed in this repository (`CONTACT_CURRENT_A=0` by default).
3. `CONTACT_IGNORE_MS` defaults to 200 ms to exclude startup current; choose this
   from your traces. `CONTACT_SUSTAIN_MS` defaults to 150 ms and must span at least
   two sampling intervals (three high samples for a 100 ms dwell at 50 ms sampling).
   Ignore plus dwell plus one sample must fit strictly inside `COMMAND_MS`.
   The interval settings are provisional until tested on your mechanism.
4. CLOSE checks every healthy 50 ms sample after the ignore window. Current must
   stay at or above the threshold for the dwell. A low reading or an excessive
   sampling gap restarts the dwell. Sensor/electrical faults stop and clear the
   observation; overcurrent is never counted as contact.
5. On contact, firmware detaches PWM immediately and completes CLOSE with
   `contact_checked=true`, `current_contact_detected=true`. If the command window
   expires first, it detaches PWM and returns `ok=false`, `completed=true`,
   `contact_checked=true`, `current_contact_detected=false`. Enabled detection with
   invalid sensor/threshold/timing configuration rejects CLOSE before movement.

Optional strict ROS bench use, after rebuilding interfaces and flashing:

```bash
scripts/cablebot.sh gripper-serial \
  -p serial_device:=/dev/ttyACM0 -p command_enabled:=true \
  -p open_angle_deg:=145.0 -p close_angle_deg:=35.0 \
  -p require_current_contact:=true
# Another sourced terminal, after inspection/rearm:
scripts/cablebot.sh gripper-close
scripts/cablebot.sh gripper-telemetry
```

Example angles only. `require_current_contact=true` adds `require_contact:true` to
CLOSE and fails if the response lacks both contact flags, including legacy firmware
that only reports command completion. Firmware rejects such a request when its
contact detector is disabled. This setting also exists under
`gripper_controller.ros__parameters` in central YAML and defaults to false.

`/gripper/control` responses expose `contact_checked` and
`current_contact_detected` separately from command `success`/`reason`. Telemetry
contains the selected-state/INA219 mode, those flags plus `contact_command_id`, referring to the last observed
CLOSE. New motion, STOP, REARM or a sensor fault clears that history; communication
staleness also clears it on the host. A historical observation is **not** a live
retention signal after PWM detaches. OPEN/HOME do not perform contact detection.

The added ROS service/message fields require rebuilding `cablebot_interfaces`,
`cablebot_gripper` and downstream consumers before restarting ROS nodes:

```bash
source /opt/ros/humble/setup.bash
PYTHONNOUSERSITE=1 colcon build --symlink-install
source scripts/env.sh
```

Even a sustained rise could mean a jam or end stop. Validate true/false detections
against independently observed contact and actual jaw position. Keep target
travel away from mechanism stops. Continuing to hold and verifying retention
would require a separately validated holding/control policy and additional
feedback. This feature retains bounded commands and PWM detach; it does not add
continuous squeezing, lift validation or autonomous pickup.

## Current calibration tool

See [current calibration](../CURRENT_CALIBRATION.md) for the repository's
`firmware/calibrate_gripper.py` tool. It records idle, opening, empty-closing and
cable-grip trials over the existing USB telemetry protocol, saves CSV/JSON and
summarises repeated measurements. Motion is explicit; it does not bypass firmware
limits, implicitly REARM, infer grip or change settings. `--rearm` is an explicit
per-trial option after bench inspection. Disable firmware
startup homing before passive sensor checks.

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
