# Teensy 4.1 servo gripper with FSR

The current sketch uses a bare two-wire FSR (nominal 0–5 kg range) and the pin-6
servo. INA219 hardware, electrical telemetry and current cutoff have been removed.
The FSR reports raw ADC counts, not calibrated kilograms/newtons or retained grip.

## Wiring

```text
Teensy 3.3V ── FSR ──●── A0 (pin 14)
                     │
                   10 kΩ
                     │
                 Teensy GND
```

Either FSR lead can be used. Power the servo from its suitable external PSU,
with PSU negative, Teensy GND and divider GND connected. Servo signal is pin 6.
Never connect the divider to the servo supply or 5V. Teensy inputs accept at most
3.3V. Mount the FSR under a compliant pad in the jaw's force path. The 10 kΩ
resistor is a starting value; evaluate sensitivity with the actual mounted jaw.

References: [PJRC Teensy 4.1](https://www.pjrc.com/store/teensy41.html),
[FSR divider guide](https://learn.adafruit.com/force-sensitive-resistor-fsr/using-an-fsr).

## Servo holding

The servo is attached on the first move after REARM and then stays attached: each
OPEN/CLOSE/HOME just writes a new target (plain `Servo` usage) and the servo keeps holding
it after the command window (`COMMAND_MS`). Telemetry `servo_holding` shows this. It is
released only by STOP, a fault, a sensor-mode change or USB disconnect. Earlier versions
detached the signal after every window, so the jaws went limp and sprang back, and every
move began with a re-attach (inconsistent fast/slow starts). Holding draws current while
squeezing: choose a CLOSE angle that just grips, especially while FSR contact detection is
disabled.

## Firmware setup

Install Teensyduino, select Teensy 4.1 and USB Type Serial, and install ArduinoJson
7 and Servo. Open `teensy_gripper.ino` with both local headers alongside it.
Review `gripper_config.h` before uploading. Existing nominal SF3218MG mapping is
500–2500 µs over 0–270°; allowed mechanism commands remain 0–180°. These limits
are not measured calibration. Actuation remains enabled for the requested bench
setup. HOME is 90°, not measured homing. Startup HOME is now disabled, and periodic
telemetry is enabled so sensor-only tests stay passive and ROS watchdogs work.

Acquisition explicitly uses 12-bit ADC (0–4095) with eight-sample averaging.
Voltage is estimated using nominal 3.3V. Saturation at 4095 faults and detaches PWM;
it is never accepted as contact. Zero is a valid unloaded reading: an unplugged
FSR or short to ground cannot be distinguished from no pressure with this divider.
There is no current/voltage protection or calibrated maximum-force cutoff.
Use appropriate supply protection and inspect loading during bench tests.

## Simple bench tests (no ROS required)

Stop ROS and Serial Monitor first; use one serial owner. Flash the updated sketch.
The Python tool uses only the system Python standard library and shared transport.
Run from the repository root:

```bash
# FSR only: press by hand; no REARM or servo movement. Optional new CSV file.
/usr/bin/python3 firmware/test_gripper.py sensor --seconds 15 --csv /tmp/fsr-trial.csv

# Servo only: FSR disabled; choose a mechanically safe angle yourself.
/usr/bin/python3 firmware/test_gripper.py servo --rearm --command OPEN --angle-deg 100

# Both: monitor force while commanding one bounded servo movement.
/usr/bin/python3 firmware/test_gripper.py both --rearm --command CLOSE --angle-deg 80
```

Angles above are examples, not travel calibration. Add `--device /dev/ttyACM1` if
needed. Each invocation selects its mode and disarms before testing. Motion needs
explicit `--rearm` and `--command`; it performs one command, never an automatic
sweep or loop. Fresh mode-matching telemetry is required. Failure, timeout, Ctrl-C
and normal exit request STOP. STOP detaches PWM and latches a fault; it does not
remove servo power or guarantee stopping/holding. The next motion test explicitly
rearms. Sensor-only mode can display readings while STOP remains latched; it
never clears that latch. `--seconds` is observation time after command completion; servo movement
remains limited to firmware `COMMAND_MS` (1000 ms).

## Calibrate contact

1. Leave `FORCE_CONTACT_ENABLED=false`. Record unloaded readings, jaw/pad preload,
   free closing and gentle cable contact with repeated `sensor`/`both` trials.
2. Choose a raw ADC threshold that reliably separates cable contact from preload
   and noise. Do not map 0–4095 linearly to 0–5 kg. Sensor mounting and response
   determine the measured threshold; no threshold is supplied here.
3. Set `CONTACT_THRESHOLD_ADC` to your measured value (1–4094), set
   `FORCE_CONTACT_ENABLED=true`, review timing and reflash. Default threshold 0
   deliberately prevents enabling contact detection without calibration.
4. Run `both --rearm --command CLOSE --angle-deg <safe-angle> --require-contact`.
   CLOSE ignores the first 200 ms and requires 150 ms of consecutive high samples
   at 50 ms intervals. Dips, invalid samples and long gaps reset the dwell. It
   detaches PWM on contact; timeout without contact returns failure.

Detection applies to CLOSE only. It is jaw contact, not proof of cable retention
once PWM is detached. No continuous hold or force regulation is implemented.

## ROS 2 Humble

Rebuild interfaces and consumers after this breaking interface/protocol change:

```bash
source /opt/ros/humble/setup.bash
PYTHONNOUSERSITE=1 colcon build --symlink-install
source scripts/env.sh
scripts/cablebot.sh gripper-serial -p use_fsr:=true -p command_enabled:=true
# In another sourced terminal, inspect telemetry before rearming:
ros2 topic echo /gripper/telemetry
scripts/cablebot.sh gripper-rearm
scripts/cablebot.sh gripper-open
# After calibrating and enabling firmware detection, enable strict CLOSE with:
# -p require_force_contact:=true
```

`use_fsr` defaults true and is read-only until restart. `use_fsr:=false` explicitly
selects timed open-loop commands and requires `require_force_contact:=false`.
Old `use_ina219` / `require_current_contact` settings must be removed from local
YAML. Shared config retains command_enabled=false and strict contact=false.

## Serial contract

New firmware and host must be used together. JSON lines at 115200 baud:

```json
{"cmd":"SET_SENSOR_MODE","use_fsr":true,"id":1}
{"cmd":"REARM","id":2}
{"cmd":"CLOSE","angle_deg":80,"require_contact":true,"id":3}
{"cmd":"STOP","id":4}
```

Mode selection acknowledges `sensor_mode_selected` and `fsr_enabled`, disarms and
preserves latched faults. No sampling occurs before mode selection or in explicit
open-loop mode. Motion requires REARM, fresh valid samples when FSR is selected,
valid angle/pulse configuration and no fault. Switching while active is rejected.
Replies include `id`, `ok`, `completed`, `contact_checked` and
`force_contact_detected`. ACK alone never means completion. Telemetry includes
`force_raw_adc`, `force_voltage_v`, mode, validity, fault, commanded pulse,
PWM activity and historical CLOSE contact with `contact_command_id`.
OPEN/HOME/STOP/REARM/new commands and faults clear contact history.

The existing measured-width `MOVE` action is still explicitly rejected by this
reference sketch. FSR contact does not manufacture jaw width or mission retention
feedback. Mission execution, calibration and collision gates are unchanged.
The updated sketch compiled for Teensy 4.1 using the installed Teensy toolchain.
Flashing and physical validation remain required.
