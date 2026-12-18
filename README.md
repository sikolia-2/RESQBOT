# RESQBOT

Six-wheel rocker-bogie rover controlled by an ESP8266 NodeMCU.

## Current hardware baseline

- 4 × 25GA-370 DC gear motors (12 V, nominal 130 RPM)
- 1 × L298N dual H-bridge motor driver
- Two motors in parallel per side (left channel and right channel)
- NodeMCU ESP8266
- RCWL-0516 motion/radar sensor
- SG90 scanning servo
- LED and buzzer

## Firmware

The Blynk-enabled firmware is in:

`firmware/esp8266/RESQBOT/RESQBOT.ino`

### GPIO mapping

| Function | NodeMCU pin |
|---|---|
| L298N IN1 | D1 |
| L298N IN2 | D2 |
| L298N IN3 | D5 |
| L298N IN4 | D6 |
| RCWL-0516 OUT | D0 |
| SG90 signal | D4 |
| LED | D7 |
| Buzzer | D8 |

## Blynk virtual pins

| Virtual pin | Function | Datastream |
|---|---|---|
| V0 | Forward | Integer, 0–1 |
| V1 | Reverse | Integer, 0–1 |
| V2 | Left | Integer, 0–1 |
| V3 | Right | Integer, 0–1 |
| V4 | Stop | Integer, 0–1 |
| V5 | Radar scan | Integer, 0–1 |
| V6 | Servo center | Integer, 0–1 |
| V7 | Motion detected | Integer, 0–1, device to app |
| V8 | LED state | Integer, 0–1, device to app |
| V9 | Connection state | Integer, 0–1, device to app |

Configure V0–V6 button widgets as PUSH controls with 0 as OFF and 1 as ON. The direction buttons must send both press and release states.

## Local credentials

1. Copy `secrets.example.h` to `secrets.h` in the same firmware folder.
2. Fill in Blynk Template ID, Template Name, Device Auth Token, Wi-Fi SSID and password.
3. Keep `secrets.h` private. It is excluded by `.gitignore`.

## Build target

Arduino IDE / Arduino CLI:
- Board: NodeMCU 1.0 (ESP-12E Module)
- ESP8266 Arduino core: 3.x
- Blynk library: 1.4.0 or compatible current release
- Servo library: ESP8266-compatible Servo library

## Safety notes

- The firmware stops the motors at startup and when Wi-Fi/Blynk connectivity is lost.
- Reconnection does not resume a previous movement command.
- A 10-second movement watchdog stops motion if no new movement command is received.
- Test with the wheels raised before floor testing.
- Two motors in parallel on each L298N channel can exceed the driver's current capability. Verify the combined running and stall current and driver thermal limits before loaded operation. A successful compile does not prove the motor driver is electrically suitable.
- D8/GPIO15 is a boot-strapping pin. The buzzer interface must not pull it HIGH during reset.
