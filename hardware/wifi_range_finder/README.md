# Wi-Fi range finder

Stand-alone sketch for the Arduino UNO R4 WiFi that joins a phone hotspot, reads the hotspot's
signal strength (RSSI) every 500 ms and shows an estimated distance in metres on the built-in LED
matrix. It was the first Wi-Fi step of the Saturday "find the phone" experiment, before the
signal was used to steer the rover.

- Smoothing: each new reading counts for 20 %.
- Distance model: `d = 10 ^ ((RSSI_1m - RSSI) / (10 * n))` with `n = 2.5`.
- Calibration: hold the phone exactly 1 m away and send `c` in the Serial Monitor (115200 baud).
  After 10 seconds the sketch prints the measured 1 m value; copy it into `rssiAtOneMetre`.
- The LED matrix shows two short dashes when there is no reading, three bars above 99.9 m, and a
  cross if the Wi-Fi module does not respond.

Before uploading, set `WIFI_SSID` and `WIFI_PASSWORD` to your own hotspot. Do not commit real
credentials.

RSSI gives only a rough distance and no direction. On our rover the calibrated value was about
−53.7 dBm at 1 m and −60 dBm at 3 m (see `../wayfinder_rover/TODO.md`).
