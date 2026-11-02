# Gripper current calibration

Run `calibrate_gripper.py` from this repository with Ubuntu 22.04's system Python
3.10. It uses the production serial transport, with no ROS graph, pyserial or
additional Python dependencies. Keep the `src/cablebot_gripper` source beside
`firmware`; the script is not a standalone file to copy away from the repository.

It records labelled trials and helps choose an **overcurrent protection candidate**.
It does not calibrate servo pulse endpoints, prove contact/retention, infer a safe
current from the servo's torque label, or write/flash firmware settings.

## Prepare the bench

- Stop the ROS gripper node, Arduino Serial Monitor and all other serial owners.
- Set firmware `HOME_ON_STARTUP=false` before motion trials: an explicit REARM
  could otherwise trigger the pending 90-degree startup home before your trial.
  Idle recording never rearms, so mode selection alone cannot start homing.
  This script does not change the firmware homing setting.
- Configure the actual shunt resistance (`R100` = 0.1 ohm), and
  verify the sensor against a known load before setting `SHUNT_VERIFIED=true`.
  The tool requires valid, shunt-verified, fault-free telemetry.
- Keep `CURRENT_CONTACT_ENABLED=false` during baseline data collection, so contact
  detection does not stop the trial early or reject empty closing.
- Initially leave `ACTUATION_ENABLED=false` for an idle sensor check. For motion,
  first configure measured pulse/travel bounds and conservative provisional
  current/voltage limits based on the weakest component and a current-limited
  bench supply. Enable actuation and upload only after those checks. This tool
  cannot bootstrap motion from the repository's deliberately unset limits.
- Use the external 5 V servo supply and common ground described in the
  [firmware guide](teensy_gripper/README.md). Check voltage at the servo under load;
  the fitted shunt and wiring introduce voltage drop. Do not deliberately jam or
  hold the servo at its mechanical stop to collect a stall-current sample.

After flashing the updated sketch once, INA219 selection is a runtime serial
command; the old firmware `USE_INA219` flag has been removed. The calibration tool
always selects INA219 mode because it requires measurements. Mode selection itself
disarms movement and preserves faults; `--rearm` is still explicit for motion.

The existing Teensy command window is bounded and detaches PWM when complete;
this does not guarantee that the mechanism holds a cable afterwards.

## Record one trial at a time

Use a stable `/dev/serial/by-id/...` path where available. Output directories must
be new: each contains `samples.csv` and `summary.json`. Failed trials also preserve
the readings collected before failure. Store trials under ignored `recordings/`.

```bash
/usr/bin/python3 firmware/calibrate_gripper.py record \
  --device /dev/ttyACM0 --label idle --seconds 5 \
  --output recordings/gripper_current/idle_01
```

The tool first sends `SET_SENSOR_MODE` with `use_ina219=true` and checks the
acknowledgement and subsequent sensor-enabled telemetry. Idle recording sends
**no servo movement commands**, including no REARM or HOME. Firmware
startup motion must be disabled separately before subsequent motion trials as above. Wait for a command window to
finish before starting an idle trial; idle trials containing active PWM are rejected.
Record repeated idle trials first, before motion trials latch STOP.

For motion trials, manually position/inspect the mechanism first and choose safe
angles. The angles below are examples, not calibrated positions. `--seconds`
must be at least `--timeout` (default 3 s) so the complete command window fits.

```bash
/usr/bin/python3 firmware/calibrate_gripper.py record \
  --device /dev/ttyACM0 --label open --command OPEN --angle-deg 145 --rearm \
  --output recordings/gripper_current/open_01

# Start from an inspected open position, with no cable between the jaws.
/usr/bin/python3 firmware/calibrate_gripper.py record \
  --device /dev/ttyACM0 --label free_close --command CLOSE --angle-deg 35 --rearm \
  --output recordings/gripper_current/free_close_01

# Reopen, then place the cable at the intended gripping point before this trial.
/usr/bin/python3 firmware/calibrate_gripper.py record \
  --device /dev/ttyACM0 --label cable_grip --command CLOSE --angle-deg 35 --rearm \
  --notes 'USB-A cable, trial 1; independently inspect whether it was retained' \
  --output recordings/gripper_current/cable_grip_01
```

Every commanded trial sends STOP on completion, error or Ctrl-C and therefore
latches the MCU stop. **Inspect the mechanism and explicitly REARM before the next
motion trial**. The examples include `--rearm`, which explicitly requests REARM
before that trial; omit it to preserve a latched stop/fault and let the trial fail.
The MCU still validates its configuration and electrical readings before rearming.
There is no retry or implicit fault reset. This avoids switching between serial
owners just to rearm.
STOP sending does not confirm physical stopping or remove servo supply power.

Motion labels require their matching `--command`; there is no automatic repeated
sweep or cable handling. Reopen deliberately before every closing trial, and
reposition the cable yourself. Repeat each label at least three times, using
unique names `_02`, `_03`, etc. Include representative cables, motion directions
and starting positions, not only the easiest successful closure.

## Review results

```bash
/usr/bin/python3 firmware/calibrate_gripper.py report \
  recordings/gripper_current/*/summary.json
```

Each trial contains mean, 95th-percentile and peak absolute sampled current,
minimum measured load-side bus voltage, sample counts and active-PWM sample count.
The report groups observed peaks by label. Failed trials, short trials (fewer than
10 usable samples by default), and motion trials without active telemetry are
excluded. Review excluded/failed trials rather than treating them as zero current.
The tool does not recommend a threshold until every label has at least three
accepted trials and you supply both a margin and a ceiling:

```bash
# EXAMPLE numbers only: choose both from your bench/component evidence.
/usr/bin/python3 firmware/calibrate_gripper.py report \
  recordings/gripper_current/*/summary.json \
  --margin-a 0.2 --ceiling-a 1.0
```

The candidate is `highest observed absolute current + supplied margin`, only if
strictly below the supplied ceiling. The ceiling must reflect the weakest supply,
wiring, shunt and board limit; the advertised 3.2 A measurement range alone does
not establish a safe continuous current. No candidate is emitted if there is
insufficient evidence or headroom. The tool never clamps a candidate down to an
unsafe value or edits `MAX_CURRENT_A` itself.

A returned candidate still needs careful independent bench validation before you
copy it into `gripper_config.h` and rebuild/upload. Telemetry is normally 100 ms
while firmware checks at 50 ms, so recorded peaks can miss readings that trip
firmware. Neither captures every electrical transient. Do not simply raise a
limit after a trip; inspect the cause and the component limits.

Current measurements do not distinguish a cable from a jam/end stop. No grip
threshold is inferred by this tool. The optional [firmware contact detector](teensy_gripper/README.md#current-based-contact-detection-for-close)
can use a manually calibrated threshold and dwell after baseline collection.
The CSV preserves contact flags/command ID when that firmware is used. Independent
contact/position/retention evidence is still needed for the mission.

## Hardware-free checks

```bash
/usr/bin/python3 tests/test_gripper_calibration.py
```

These use synthetic pseudo-terminal data and fixture reports. They do not validate
physical current accuracy, the loaded Teensy sketch, actual motion or grip.
