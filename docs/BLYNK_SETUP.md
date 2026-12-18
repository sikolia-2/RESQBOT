# Blynk IoT setup — RESQBOT

## 1. Create a template

In Blynk.Console, create a template:
- Name: RESQBOT
- Hardware: ESP8266
- Connection: Wi-Fi

The configured template is named RESQBOT and uses Template ID `TMPL2ggEKBwiA`.

## 2. Create datastreams

Create these Virtual Pin datastreams. Use Integer type and min 0 / max 1.

| Pin | Name | Direction |
|---|---|---|
| V0 | Forward | App to device |
| V1 | Reverse | App to device |
| V2 | Left | App to device |
| V3 | Right | App to device |
| V4 | Stop | App to device |
| V5 | Radar Scan | App to device |
| V6 | Servo Center | App to device |
| V7 | Motion Detected | Device to app |
| V8 | LED State | Device to app |
| V9 | Connection | Device to app |

## 3. Add dashboard widgets

Add Button widgets for V0 through V6. Set the four movement buttons to PUSH mode, with ON=1 and OFF=0. Set Stop, Radar Scan and Servo Center to PUSH as well.

Add LED / Value Display widgets for V7, V8 and V9. Set their labels to Motion, LED and Connection.

## 4. Create a device

Create a device from the RESQBOT template. Copy its Device Auth Token.

## 5. Local firmware secrets

Copy `secrets.example.h` to `secrets.h` beside `RESQBOT.ino`, then enter:
- Template ID
- Template Name
- Device Auth Token
- Wi-Fi SSID
- Wi-Fi password

Do not paste credentials into source files committed to GitHub.

## 6. Upload

Select NodeMCU 1.0 (ESP-12E Module), the correct COM port, and upload. Open Serial Monitor at 115200 baud.

The firmware is not considered hardware-validated until the connection, direction controls, stop behaviour, radar and servo are tested on the actual rover.

## 7. Safety behaviour

- Direction controls stop on release.
- Emergency Stop has priority over every movement command.
- Wi-Fi or Blynk loss stops the motors.
- Reconnection does not restart the previous motion command.
- A 10-second movement watchdog provides additional protection if control updates stop.
