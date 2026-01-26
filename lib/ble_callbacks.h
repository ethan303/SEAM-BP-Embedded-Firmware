#include "NimBLEServer.h"
#include "NimBLEDevice.h"
#ifndef BLE_CALLBACKS_H
#define BLE_CALLBACKS_H

class SEAMBPServerCallbacks : public NimBLEServerCallbacks {
    void onConnect(NimBLEServer*, NimBLEConnInfo&);
    void onDisconnect(NimBLEServer*, NimBLEConnInfo&, int);
};



class SEAMBPCharacteristicCallbacks : public NimBLECharacteristicCallbacks {
    // Create own instance of CharacteristicCallbacks
    void onStatus(NimBLECharacteristic*, int);
};

#endif