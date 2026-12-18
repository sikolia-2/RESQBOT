/*
  RESQBOT - Six-wheel rocker-bogie rover
  Controller: ESP8266 NodeMCU
  Motor driver: 1 x L298N
  Drive: 4 x 25GA-370 motors, two motors in parallel per side

  L298N:
    Left side:  OUT1/OUT2, driven by IN1=D1 and IN2=D2
    Right side: OUT3/OUT4, driven by IN3=D5 and IN4=D6
    ENA/ENB jumpers fitted (full-speed direction control)

  Peripherals:
    RCWL-0516 OUT -> D0
    SG90 signal   -> D4
    LED           -> D7 through 220 ohm resistor
    Buzzer        -> D8 (GPIO15 boot-strapping pin)

  Blynk Virtual Pins:
    V0 Forward button (PUSH, 0/1)
    V1 Reverse button (PUSH, 0/1)
    V2 Left button    (PUSH, 0/1)
    V3 Right button   (PUSH, 0/1)
    V4 Stop button    (PUSH, 0/1)
    V5 Radar scan     (PUSH, 0/1)
    V6 Servo center   (PUSH, 0/1)
    V7 Motion status  (device -> app, 0/1)
    V8 LED status     (device -> app, 0/1)
    V9 Connection     (device -> app, 0/1)

  Safety:
    - All motors stop at startup.
    - All motors stop when Wi-Fi or Blynk connectivity is lost.
    - All motors stop when a movement button is released (if it is
      still the active command).
    - STOP overrides all movement commands.
    - A newly pressed direction replaces the previous direction.
    - No automatic restart of movement after reconnection.

  IMPORTANT ELECTRICAL LIMITATION:
    Two 25GA-370 motors are connected in parallel on each L298N channel.
    Confirm combined running and stall current against the L298N module's
    actual capability before operating under load. Do not assume this
    arrangement is safe merely because the sketch compiles.
*/

#include <Arduino.h>
#include <ESP8266WiFi.h>

// Local-only credentials. Copy secrets.example.h to secrets.h and fill it in.
#include "secrets.h"

#define BLYNK_PRINT Serial
#include <BlynkSimpleEsp8266.h>
#include <Servo.h>

// ---------------- Physical GPIO assignments ----------------
const uint8_t LEFT_IN1  = D1;
const uint8_t LEFT_IN2  = D2;
const uint8_t RIGHT_IN1 = D5;
const uint8_t RIGHT_IN2 = D6;

const uint8_t RADAR_PIN  = D0;
const uint8_t SERVO_PIN  = D4;
const uint8_t LED_PIN    = D7;
const uint8_t BUZZER_PIN = D8;

// Change to true only if that side's wheels physically run backward
// when the corresponding forward direction is commanded.
const bool INVERT_LEFT_DIRECTION  = false;
const bool INVERT_RIGHT_DIRECTION = false;

// ---------------- Blynk configuration ----------------
BlynkTimer timer;
const unsigned long WIFI_RETRY_INTERVAL_MS = 5000;
unsigned long lastWiFiAttempt = 0;
bool wasBlynkConnected = false;
const unsigned long MOVEMENT_WATCHDOG_MS = 10000;
unsigned long lastMovementUpdate = 0;
unsigned long lastDiagnosticsUpdate = 0;
const unsigned long DIAGNOSTICS_INTERVAL_MS = 5000;

// ---------------- Movement state ----------------
enum MotionCommand : uint8_t {
  MOTION_STOP,
  MOTION_FORWARD,
  MOTION_REVERSE,
  MOTION_LEFT,
  MOTION_RIGHT
};

MotionCommand activeMotion = MOTION_STOP;

// ---------------- Servo state ----------------
Servo radarServo;
const int SERVO_CENTER = 90;
const int SERVO_MIN = 30;
const int SERVO_MAX = 150;
int servoAngle = SERVO_CENTER;
int servoStep = 2;
bool servoScanning = false;
unsigned long lastServoUpdate = 0;
const unsigned long SERVO_SCAN_INTERVAL_MS = 30;

// ---------------- Radar and buzzer state ----------------
bool radarDetected = false;
bool previousRadarState = false;
bool buzzerActive = false;
unsigned long buzzerStartTime = 0;
const unsigned long BUZZER_DURATION_MS = 150;

// ---------------- Forward declarations ----------------
void stopMotors();
void applyMotion(MotionCommand command);
void updateServoScan();
void updateRadar();
void updateBuzzer();
void startServoScan();
void centerServo();
void handleConnectivity();
void updateMovementWatchdog();
void printConnectionDiagnostics();

// ---------------- Motor helpers ----------------
void writeLeftDirection(bool in1, bool in2) {
  if (INVERT_LEFT_DIRECTION) {
    bool temp = in1;
    in1 = in2;
    in2 = temp;
  }
  digitalWrite(LEFT_IN1, in1 ? HIGH : LOW);
  digitalWrite(LEFT_IN2, in2 ? HIGH : LOW);
}

void writeRightDirection(bool in3, bool in4) {
  if (INVERT_RIGHT_DIRECTION) {
    bool temp = in3;
    in3 = in4;
    in4 = temp;
  }
  digitalWrite(RIGHT_IN1, in3 ? HIGH : LOW);
  digitalWrite(RIGHT_IN2, in4 ? HIGH : LOW);
}

void stopMotors() {
  writeLeftDirection(false, false);
  writeRightDirection(false, false);
  activeMotion = MOTION_STOP;
}

void applyMotion(MotionCommand command) {
  // Fail closed: never accept a movement command without both links.
  if (command != MOTION_STOP &&
      (WiFi.status() != WL_CONNECTED || !Blynk.connected())) {
    stopMotors();
    Serial.println(F("Movement rejected: Blynk/Wi-Fi not connected"));
    return;
  }

  switch (command) {
    case MOTION_FORWARD:
      Serial.println(F("Motor outputs: FORWARD D1/D5=HIGH, D2/D6=LOW"));
      writeLeftDirection(true, false);
      writeRightDirection(true, false);
      break;

    case MOTION_REVERSE:
      Serial.println(F("Motor outputs: REVERSE D1/D5=LOW, D2/D6=HIGH"));
      writeLeftDirection(false, true);
      writeRightDirection(false, true);
      break;

    case MOTION_LEFT:
      Serial.println(F("Motor outputs: LEFT L back, R forward"));
      writeLeftDirection(false, true);
      writeRightDirection(true, false);
      break;

    case MOTION_RIGHT:
      Serial.println(F("Motor outputs: RIGHT L forward, R back"));
      writeLeftDirection(true, false);
      writeRightDirection(false, true);
      break;

    case MOTION_STOP:
    default:
      writeLeftDirection(false, false);
      writeRightDirection(false, false);
      command = MOTION_STOP;
      break;
  }

  activeMotion = command;
}

void pressMotion(MotionCommand command) {
  lastMovementUpdate = millis();
  applyMotion(command);
}

void releaseMotion(MotionCommand releasedCommand) {
  // A release from an older button must not cancel a newer command.
  Serial.print(F("V button release received: "));
  Serial.println(releasedCommand);
  if (activeMotion == releasedCommand) {
    stopMotors();
  }
}

void updateMovementWatchdog() {
  if (activeMotion == MOTION_STOP) {
    return;
  }

  if (millis() - lastMovementUpdate >= MOVEMENT_WATCHDOG_MS) {
    stopMotors();
    Serial.println(F("Movement watchdog: motors stopped"));
  }
}

// ---------------- Blynk movement controls ----------------
BLYNK_WRITE(V0) {
  Serial.print(F("V0 Forward received: "));
  Serial.println(param.asInt());
  if (param.asInt()) pressMotion(MOTION_FORWARD);
  else releaseMotion(MOTION_FORWARD);
}

BLYNK_WRITE(V1) {
  Serial.print(F("V1 Reverse received: "));
  Serial.println(param.asInt());
  if (param.asInt()) pressMotion(MOTION_REVERSE);
  else releaseMotion(MOTION_REVERSE);
}

BLYNK_WRITE(V2) {
  Serial.print(F("V2 Left received: "));
  Serial.println(param.asInt());
  if (param.asInt()) pressMotion(MOTION_LEFT);
  else releaseMotion(MOTION_LEFT);
}

BLYNK_WRITE(V3) {
  Serial.print(F("V3 Right received: "));
  Serial.println(param.asInt());
  if (param.asInt()) pressMotion(MOTION_RIGHT);
  else releaseMotion(MOTION_RIGHT);
}

BLYNK_WRITE(V4) {
  if (param.asInt()) {
    stopMotors();
    // Reset dashboard direction buttons to released state.
    Blynk.virtualWrite(V0, 0);
    Blynk.virtualWrite(V1, 0);
    Blynk.virtualWrite(V2, 0);
    Blynk.virtualWrite(V3, 0);
    Serial.println(F("REMOTE STOP"));
  }
}

BLYNK_WRITE(V5) {
  if (param.asInt()) startServoScan();
  else {
    // Releasing scan leaves it scanning; use V6 to center/stop.
  }
}

BLYNK_WRITE(V6) {
  if (param.asInt()) centerServo();
}

BLYNK_CONNECTED() {
  // Never restore a previous movement command on reconnect.
  stopMotors();
  Blynk.virtualWrite(V7, radarDetected ? 1 : 0);
  Blynk.virtualWrite(V8, radarDetected ? 1 : 0);
  Blynk.virtualWrite(V9, 1);
  Serial.println(F("Blynk connected; motors remain stopped"));
}

BLYNK_DISCONNECTED() {
  stopMotors();
  Serial.println(F("Blynk disconnected: motors stopped"));
}

// ---------------- Servo control ----------------
void centerServo() {
  servoScanning = false;
  servoAngle = SERVO_CENTER;
  radarServo.write(SERVO_CENTER);
  Serial.println(F("Radar servo centered"));
}

void startServoScan() {
  servoScanning = true;
  servoAngle = SERVO_MIN;
  servoStep = 2;
  radarServo.write(servoAngle);
  lastServoUpdate = millis();
  Serial.println(F("Radar servo scan started"));
}

void updateServoScan() {
  if (!servoScanning) return;

  const unsigned long now = millis();
  if (now - lastServoUpdate < SERVO_SCAN_INTERVAL_MS) return;

  lastServoUpdate = now;
  servoAngle += servoStep;

  if (servoAngle >= SERVO_MAX) {
    servoAngle = SERVO_MAX;
    servoStep = -2;
  } else if (servoAngle <= SERVO_MIN) {
    servoAngle = SERVO_MIN;
    servoStep = 2;
  }

  radarServo.write(servoAngle);
}

// ---------------- Radar, LED and buzzer ----------------
void triggerBuzzer() {
  digitalWrite(BUZZER_PIN, HIGH);
  buzzerActive = true;
  buzzerStartTime = millis();
}

void updateBuzzer() {
  if (buzzerActive &&
      millis() - buzzerStartTime >= BUZZER_DURATION_MS) {
    digitalWrite(BUZZER_PIN, LOW);
    buzzerActive = false;
  }
}

void updateRadar() {
  radarDetected = (digitalRead(RADAR_PIN) == HIGH);
  digitalWrite(LED_PIN, radarDetected ? HIGH : LOW);

  if (radarDetected && !previousRadarState) {
    Serial.println(F("Radar: motion detected"));
    triggerBuzzer();
  }

  previousRadarState = radarDetected;
}

void publishStatus() {
  if (!Blynk.connected()) return;

  Blynk.virtualWrite(V7, radarDetected ? 1 : 0);
  Blynk.virtualWrite(V8, radarDetected ? 1 : 0);
  Blynk.virtualWrite(V9, 1);
}

void printConnectionDiagnostics() {
  const unsigned long now = millis();
  if (now - lastDiagnosticsUpdate < DIAGNOSTICS_INTERVAL_MS) return;
  lastDiagnosticsUpdate = now;

  Serial.print(F("Wi-Fi status: "));
  switch (WiFi.status()) {
    case WL_CONNECTED:
      Serial.println(F("connected"));
      break;
    case WL_NO_SSID_AVAIL:
      Serial.println(F("SSID unavailable"));
      break;
    case WL_CONNECT_FAILED:
      Serial.println(F("authentication/connection failed"));
      break;
    case WL_CONNECTION_LOST:
      Serial.println(F("connection lost"));
      break;
    case WL_DISCONNECTED:
      Serial.println(F("disconnected"));
      break;
    case WL_IDLE_STATUS:
      Serial.println(F("idle"));
      break;
    default:
      Serial.println(F("unknown"));
      break;
  }
  Serial.print(F("Wi-Fi IP: "));
  Serial.println(WiFi.status() == WL_CONNECTED
                 ? WiFi.localIP().toString()
                 : String(F("not assigned")));
  Serial.print(F("Wi-Fi RSSI: "));
  Serial.println(WiFi.status() == WL_CONNECTED
                 ? String(WiFi.RSSI()) + F(" dBm")
                 : String(F("not connected")));

  IPAddress blynkAddress;
  const bool dnsResolved = WiFi.hostByName("blynk.cloud", blynkAddress) == 1;
  Serial.print(F("Blynk DNS: "));
  Serial.println(dnsResolved ? blynkAddress.toString() : String(F("failed")));
  Serial.print(F("Blynk status: "));
  Serial.println(Blynk.connected() ? F("connected") : F("disconnected"));
}

// ---------------- Connectivity and fail-safe ----------------
void handleConnectivity() {
  const unsigned long now = millis();

  if (WiFi.status() != WL_CONNECTED) {
    if (activeMotion != MOTION_STOP) {
      stopMotors();
      Serial.println(F("Wi-Fi lost: motors stopped"));
    }

    if (now - lastWiFiAttempt >= WIFI_RETRY_INTERVAL_MS) {
      lastWiFiAttempt = now;
      WiFi.reconnect();
    }
    return;
  }

  const bool connectedNow = Blynk.connected();

  if (wasBlynkConnected && !connectedNow) {
    stopMotors();
    Serial.println(F("Blynk disconnected: motors stopped"));
  }

  wasBlynkConnected = connectedNow;
}

// ---------------- Setup ----------------
void setup() {
  // D8/GPIO15 is a boot-strapping pin. Keep its output LOW at startup.
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  pinMode(LEFT_IN1, OUTPUT);
  pinMode(LEFT_IN2, OUTPUT);
  pinMode(RIGHT_IN1, OUTPUT);
  pinMode(RIGHT_IN2, OUTPUT);
  stopMotors();

  pinMode(RADAR_PIN, INPUT);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  radarServo.attach(SERVO_PIN);
  radarServo.write(SERVO_CENTER);

  Serial.begin(115200);

  Serial.println();
  Serial.println(F("================================"));
  Serial.println(F(" RESQBOT BLYNK FIRMWARE"));
  Serial.println(F(" ESP8266 + 4 x 25GA-370"));
  Serial.println(F("================================"));

  WiFi.mode(WIFI_STA);
  WiFi.persistent(false);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  Blynk.config(BLYNK_AUTH_TOKEN, "blynk.cloud", 80);

  timer.setInterval(100L, updateRadar);
  timer.setInterval(20L, updateServoScan);
  timer.setInterval(20L, updateBuzzer);
  timer.setInterval(5000L, publishStatus);
  timer.setInterval(5000L, printConnectionDiagnostics);

  lastWiFiAttempt = millis();
}

// ---------------- Main loop ----------------
void loop() {
  handleConnectivity();

  if (WiFi.status() == WL_CONNECTED) {
    Blynk.run();
  }

  timer.run();
  updateMovementWatchdog();

  // Serial diagnostics retained for bench testing.
  // Serial movement commands are intentionally not enabled in this
  // Blynk-control build to avoid competing remote/local commands.
}
