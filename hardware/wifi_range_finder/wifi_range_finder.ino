#include <WiFiS3.h>
#include "Arduino_LED_Matrix.h"
#include <math.h>
#include <string.h>

// Enter your PHONE HOTSPOT credentials.
const char WIFI_SSID[] = "YOUR_HOTSPOT_SSID";
const char WIFI_PASSWORD[] = "YOUR_HOTSPOT_PASSWORD";

// Starting estimate only. Calibrate using the Serial command c.
float rssiAtOneMetre = -45.0f;
const float PATH_LOSS_N = 2.5f;
const float FILTER_ALPHA = 0.20f;

const unsigned long SAMPLE_MS = 500;
const unsigned long RETRY_MS = 10000;
const unsigned long STALE_MS = 3000;
const unsigned long CALIBRATION_MS = 10000;

ArduinoLEDMatrix matrix;
uint8_t pixels[8][12];

float filteredRssi = 0;
float distanceMetres = NAN;
bool haveReading = false;
bool wasConnected = false;
bool attemptedConnection = false;

unsigned long lastSample = 0;
unsigned long lastGoodReading = 0;
unsigned long lastConnectionAttempt = 0;

bool calibrating = false;
unsigned long calibrationStarted = 0;
float calibrationSum = 0;
unsigned int calibrationCount = 0;

const uint8_t DIGITS[10][5] = {
  {7,5,5,5,7}, // 0
  {2,6,2,2,7}, // 1
  {7,1,7,4,7}, // 2
  {7,1,7,1,7}, // 3
  {5,5,7,1,1}, // 4
  {7,4,7,1,7}, // 5
  {7,4,7,5,7}, // 6
  {7,1,1,1,1}, // 7
  {7,5,7,5,7}, // 8
  {7,5,7,1,7}  // 9
};

void drawDigit(int digit, int x) {
  for (int row = 0; row < 5; row++) {
    for (int col = 0; col < 3; col++) {
      pixels[row + 1][x + col] =
        (DIGITS[digit][row] >> (2 - col)) & 1;
    }
  }
}

void showMissing() {
  memset(pixels, 0, sizeof(pixels));

  for (int x = 1; x <= 3; x++) pixels[3][x] = 1;
  for (int x = 8; x <= 10; x++) pixels[3][x] = 1;

  matrix.renderBitmap(pixels, 8, 12);
}

void showError() {
  memset(pixels, 0, sizeof(pixels));

  for (int y = 0; y < 8; y++) {
    pixels[y][y + 2] = 1;
    pixels[y][9 - y] = 1;
  }

  matrix.renderBitmap(pixels, 8, 12);
}

void showDistance(float metres) {
  if (!isfinite(metres) || metres < 0) {
    showMissing();
    return;
  }

  memset(pixels, 0, sizeof(pixels));

  if (metres > 99.9f) {
    // Three bars: estimate exceeds display range.
    for (int x = 1; x < 11; x++) {
      pixels[1][x] = 1;
      pixels[3][x] = 1;
      pixels[5][x] = 1;
    }
  } else {
    int tenths = (int)roundf(metres * 10.0f);

    if (tenths >= 100) {
      drawDigit(tenths / 100, 0);
    }

    drawDigit((tenths / 10) % 10, 4);
    drawDigit(tenths % 10, 9);
    pixels[6][8] = 1; // Decimal point.
  }

  // Top-left indicator means calibration is running.
  if (calibrating) pixels[0][0] = 1;

  matrix.renderBitmap(pixels, 8, 12);
}

void invalidateReading() {
  haveReading = false;
  distanceMetres = NAN;
  showMissing();
}

void handleSerial() {
  while (Serial.available()) {
    char command = Serial.read();

    if (command == 'c' || command == 'C') {
      if (!haveReading || WiFi.status() != WL_CONNECTED) {
        Serial.println("Calibration unavailable: no current Wi-Fi reading.");
        continue;
      }

      calibrating = true;
      calibrationStarted = millis();
      calibrationSum = 0;
      calibrationCount = 0;

      Serial.println(
        "Calibration started. Keep phone exactly 1 metre away for 10 seconds."
      );
    }
  }
}

void finishCalibration(unsigned long now) {
  if (!calibrating ||
      now - calibrationStarted < CALIBRATION_MS) {
    return;
  }

  calibrating = false;

  if (calibrationCount < 10) {
    Serial.println("Calibration failed: too few valid samples.");
    return;
  }

  rssiAtOneMetre = calibrationSum / calibrationCount;

  Serial.print("Calibration complete. rssiAtOneMetre = ");
  Serial.println(rssiAtOneMetre, 2);
  Serial.println(
    "Copy this value into the sketch to keep it after reboot."
  );
}

void setup() {
  Serial.begin(115200);

  unsigned long started = millis();
  while (!Serial && millis() - started < 3000) {
    delay(10);
  }

  int status = WiFi.status();

  matrix.begin();
  showMissing();

  if (status == WL_NO_MODULE) {
    Serial.println("Wi-Fi module is not responding.");
    showError();

    while (true) {
      delay(1000);
    }
  }

  Serial.print("Connectivity firmware: ");
  Serial.println(WiFi.firmwareVersion());
  Serial.println("Connecting to phone hotspot...");
  Serial.println("Send c at 1 metre to calibrate.");
}

void loop() {
  handleSerial();

  unsigned long now = millis();
  int status = WiFi.status();

  if (status != WL_CONNECTED) {
    if (wasConnected) {
      Serial.println("Hotspot connection lost.");
      wasConnected = false;
    }

    if (calibrating) {
      calibrating = false;
      Serial.println("Calibration cancelled: connection lost.");
    }

    invalidateReading();

    if (!attemptedConnection ||
        now - lastConnectionAttempt >= RETRY_MS) {
      attemptedConnection = true;

      Serial.print("Connecting to ");
      Serial.println(WIFI_SSID);

      // This call may block while the module attempts a connection.
      WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
      lastConnectionAttempt = millis();
    }

    delay(10);
    return;
  }

  if (!wasConnected) {
    wasConnected = true;
    haveReading = false;

    Serial.println("Connected to phone hotspot.");
    Serial.print("Arduino IP: ");
    Serial.println(WiFi.localIP());
  }

  now = millis();
  finishCalibration(now);

  if (now - lastSample < SAMPLE_MS) {
    return;
  }
  lastSample = now;

  long rawRssi = WiFi.RSSI();

  // Reject invalid or implausible RSSI values.
  if (rawRssi >= 0 || rawRssi < -127) {
    Serial.println("Invalid RSSI reading.");

    if (haveReading &&
        now - lastGoodReading >= STALE_MS) {
      invalidateReading();
    }

    return;
  }

  if (!haveReading ||
      now - lastGoodReading >= STALE_MS) {
    filteredRssi = (float)rawRssi;
  } else {
    filteredRssi =
      FILTER_ALPHA * rawRssi +
      (1.0f - FILTER_ALPHA) * filteredRssi;
  }

  haveReading = true;
  lastGoodReading = now;

  if (calibrating) {
    calibrationSum += rawRssi;
    calibrationCount++;
  }

  distanceMetres = powf(
    10.0f,
    (rssiAtOneMetre - filteredRssi) /
      (10.0f * PATH_LOSS_N)
  );

  showDistance(distanceMetres);

  Serial.print("RSSI: ");
  Serial.print(rawRssi);
  Serial.print(" dBm | Smoothed: ");
  Serial.print(filteredRssi, 1);
  Serial.print(" dBm | Estimated distance: ");
  Serial.print(distanceMetres, 2);
  Serial.println(" m");
}