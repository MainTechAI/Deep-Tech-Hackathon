// ESP32 / ESP32-S3 / ESP32-C3 with BLE; not ESP32-S2.
// Arduino IDE: install Espressif ESP32 board package, select your exact board.
#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#define SERVICE_UUID "d4937a10-21fc-4f53-8bc7-4105805d99a0"
void setup() {
 Serial.begin(115200);
 BLEDevice::init("RobotBeacon");
 BLEServer *server = BLEDevice::createServer();
 BLEService *service = server->createService(SERVICE_UUID);
 BLECharacteristic *info = service->createCharacteristic(
   "d4937a11-21fc-4f53-8bc7-4105805d99a0", BLECharacteristic::PROPERTY_READ);
 info->setValue("RobotBeacon v1");
 service->start();
 BLEAdvertising *advertising = BLEDevice::getAdvertising();
 advertising->addServiceUUID(SERVICE_UUID);
 advertising->setScanResponse(true);
 advertising->setMinInterval(160); // 100 ms, units of 0.625 ms
 advertising->setMaxInterval(240); // 150 ms
 BLEDevice::startAdvertising();
 Serial.println("RobotBeacon advertising. Open Android app.");
}
void loop() { delay(100); }
