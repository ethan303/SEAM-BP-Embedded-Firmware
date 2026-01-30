#include "../lib/ble_callbacks.h"

bool ble_connected = false;
extern uint16_t curr_conn_handle;
void SEAMBPServerCallbacks::onConnect(NimBLEServer* server, NimBLEConnInfo& info) {
    Serial.printf("BLE TASK: Connected to mobile device\n");
    curr_conn_handle = info.getConnHandle();
    ble_connected = true;
}

void SEAMBPServerCallbacks::onDisconnect(NimBLEServer* server, NimBLEConnInfo&, int){
    Serial.printf("BLE TASK: Disconnected from mobile device\n");
    //NimBLEDevice::startAdvertising();
    ble_connected = false;
}