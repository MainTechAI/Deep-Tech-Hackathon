// For boards supported by ArduinoBLE, including UNO R4 WiFi with
// compatible connectivity firmware. Install ArduinoBLE in Library Manager.
#include <ArduinoBLE.h>
BLEService beaconService("d4937a10-21fc-4f53-8bc7-4105805d99a0");
BLEStringCharacteristic info("d4937a11-21fc-4f53-8bc7-4105805d99a0", BLERead, 32);
void setup() {
 Serial.begin(115200);
 if (!BLE.begin()) { Serial.println("BLE failed. Check board support and connectivity firmware."); while (1) { delay(1000); } }
 BLE.setLocalName("RobotBeacon");
 BLE.setAdvertisedService(beaconService);
 beaconService.addCharacteristic(info);
 BLE.addService(beaconService);
 info.writeValue("RobotBeacon v1");
 BLE.advertise();
 Serial.println("RobotBeacon advertising");
}
void loop() { BLE.poll(); }
