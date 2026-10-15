/*
  Teensy 4.1 + SunFounder 20kg Digital Servo
  Double Rack-and-Pinion Gripper Test

  ============================================================
  WIRING
  ============================================================

  Servo:
    Red wire            -> +5V to +6V external servo supply
    Brown/Black wire    -> GND of external servo supply
    Orange/Yellow wire -> Teensy pin 6

  Teensy 4.1:
    Pin 6 -> Servo signal wire
    GND   -> External servo supply GND

  IMPORTANT:
    - Do NOT power the servo directly from the Teensy.
    - Teensy GND and servo supply GND must be connected together.

  ============================================================
  CALIBRATED POSITIONS
  ============================================================

    35°  = Open
    90°  = Half-open / park position
    150° = Closed

  ============================================================
  SEQUENCE
  ============================================================

    Start at 90°
    Open to 35°
    Close to 150°
    Repeat 3 times
    Return to 90°
*/

#include <Servo.h>

Servo gripperServo;

// Servo signal pin
const int SERVO_PIN = 6;

// Calibrated gripper positions
const int OPEN_ANGLE   = 35;
const int PARK_ANGLE   = 90;
const int CLOSED_ANGLE = 150;

// Current commanded position
int currentAngle = PARK_ANGLE;

// Delay between each 1-degree movement
const int STEP_DELAY_MS = 15;

// Pause at fully open / fully closed position
const int POSITION_PAUSE_MS = 700;


// ------------------------------------------------------------
// Smooth servo movement
// ------------------------------------------------------------

void moveServoSmooth(int targetAngle)
{
    // Protect against accidentally commanding outside
    // the tested mechanical range.
    targetAngle = constrain(targetAngle, OPEN_ANGLE, CLOSED_ANGLE);

    if (targetAngle > currentAngle)
    {
        // Move toward closed
        for (int angle = currentAngle; angle <= targetAngle; angle++)
        {
            gripperServo.write(angle);
            currentAngle = angle;

            delay(STEP_DELAY_MS);
        }
    }
    else
    {
        // Move toward open
        for (int angle = currentAngle; angle >= targetAngle; angle--)
        {
            gripperServo.write(angle);
            currentAngle = angle;

            delay(STEP_DELAY_MS);
        }
    }

    Serial.print("Position reached: ");
    Serial.print(currentAngle);
    Serial.println(" degrees");
}


// ------------------------------------------------------------
// Setup
// ------------------------------------------------------------

void setup()
{
    Serial.begin(115200);

    gripperServo.attach(SERVO_PIN);

    // Startup position
    gripperServo.write(PARK_ANGLE);
    currentAngle = PARK_ANGLE;

    Serial.println("Starting at 90 degree park position.");

    delay(1500);


    // --------------------------------------------------------
    // Open and close three times
    // --------------------------------------------------------

    for (int cycle = 1; cycle <= 3; cycle++)
    {
        Serial.print("Cycle ");
        Serial.print(cycle);
        Serial.println(" - Opening");

        moveServoSmooth(OPEN_ANGLE);

        delay(POSITION_PAUSE_MS);


        Serial.print("Cycle ");
        Serial.print(cycle);
        Serial.println(" - Closing");

        moveServoSmooth(CLOSED_ANGLE);

        delay(POSITION_PAUSE_MS);
    }


    // --------------------------------------------------------
    // Return to park position
    // --------------------------------------------------------

    Serial.println("Returning to 90 degree park position.");

    moveServoSmooth(PARK_ANGLE);

    Serial.println("Test complete.");
}


// ------------------------------------------------------------
// Main loop
// ------------------------------------------------------------

void loop()
{
    // Nothing here.
    // Sequence runs once after startup.
}
