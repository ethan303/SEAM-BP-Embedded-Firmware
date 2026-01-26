#include "../lib/ble_callbacks.h"

bool ble_connected = false;
void SEAMBPServerCallbacks::onConnect(NimBLEServer* server, NimBLEConnInfo& info) {
    Serial.printf("BLE: Connected to mobile device\n");
    ble_connected = true;
}

void SEAMBPServerCallbacks::onDisconnect(NimBLEServer* server, NimBLEConnInfo&, int){
    Serial.printf("BLE: Disconnected from mobile device\n");
    NimBLEDevice::startAdvertising();
    ble_connected = false;
}