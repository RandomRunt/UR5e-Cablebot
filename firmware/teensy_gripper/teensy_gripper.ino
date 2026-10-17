// Teensy 4.1 USB Serial protocol skeleton. Requires ArduinoJson 7.
// Supply actual motor control and measured feedback; this skeleton refuses MOVE.
#include <ArduinoJson.h>
String line;
void stopMotor() { /* TODO: disable/stop your motor driver */ }
void setup() { Serial.begin(115200); line.reserve(256); stopMotor(); }
void loop() {
  while (Serial.available()) {
    char c=Serial.read();
    if (c!='\n') {
      if (line.length()<255) line+=c;
      else { line=""; stopMotor(); }
      continue;
    }
    JsonDocument request;
    if (deserializeJson(request, line)) { line=""; continue; }
    line="";
    const char *cmd=request["cmd"] | "";
    JsonDocument reply;
    reply["id"]=request["id"];
    if (!strcmp(cmd,"STOP")) {
      stopMotor(); reply["ok"]=true;
    } else {
      // TODO: non-blocking MOVE to width (m), limit effort, enforce MCU timeout.
      // Reply only after completion using measured width and object-retention signal:
      // {"id":N,"ok":true,"width":0.015,"object":true}
      // Do not equate a jam or an ACK with verified gripping.
      stopMotor(); reply["ok"]=false;
      reply["error"]="Motor/sensor implementation pending";
    }
    serializeJson(reply, Serial); Serial.println();
  }
}
