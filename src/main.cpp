#include <Arduino.h>
#include "protocentral_ads1293.h"

// ADS1293 (ECG Module) Pins
#define DRDB_PIN 6
#define CS_ECG_PIN 5
#define SCK_PIN 36
#define MOSI_PIN 35
#define MISO_PIN 37

// MAX86174A

ads1293 ecg(DRDB_PIN, CS_ECG_PIN);

void setup(){
    Serial.begin(115200);
}

void loop(){
    
}