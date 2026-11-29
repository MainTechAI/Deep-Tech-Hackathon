# RobotBeacon

Two minimal BLE beacon sketches written for the Bluetooth experiment on Saturday. Each one
advertises the service UUID `d4937a10-21fc-4f53-8bc7-4105805d99a0` under the name `RobotBeacon`,
with one readable characteristic holding the text `RobotBeacon v1`. They were used to test the
Android app against a known transmitter.

| Sketch | Board | Library |
|---|---|---|
| `ArduinoBeacon/` | Arduino UNO R4 WiFi (or another board supported by ArduinoBLE) | ArduinoBLE |
| `ESP32Beacon/` | ESP32, ESP32-S3 or ESP32-C3 (not ESP32-S2) | Espressif ESP32 core, built-in BLE |

The ESP32 version advertises every 100–150 ms.

On our UNO R4 WiFi, `BLE.begin()` failed with connectivity firmware 0.6.0 (see
`../ble_distance_finder/README.md`), so the UNO version may not start on that board.
