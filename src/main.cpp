#include <Arduino.h>
#include "protocentral_ads1293.h"

// ADS1293 (ECG Module) Pins
#define DRDB_PIN 6
#define CS_ECG_PIN 5
#define SCK_PIN 36
#define MOSI_PIN 35
#define MISO_PIN 37

// MAX86174A


// Misc Pins
#define CAP_TOUCH 10

// Function/ISR definitions
void IRAM_ATTR touchInt();

ads1293 ecg(DRDB_PIN, CS_ECG_PIN);
enum state{
    S0,
    S1,
    S2,
    SLPM
};
volatile state device_state; // Set into LPM by default
                             // volatile since variable will be changed by interrupts
volatile bool touch_lock;

void setup(){
    Serial.begin(115200);
    delay(5000);
    
    

    pinMode(CAP_TOUCH, INPUT);
    touchAttachInterrupt(CAP_TOUCH, touchInt, 50000);
    Serial.println("Configuring pins...");
    device_state = SLPM;
}

void loop(){
    switch(device_state){
        case S0:
        Serial.println("Acquiring data");
        // Might schedule raw data transmission here?
        device_state = SLPM;
        touch_lock = false;
        break;

        case S1:
        break;

        case S2:
        break;

        case SLPM:
        Serial.println("Going into Low Power mode...");
        touch_lock = false;
        device_state = S2; // Dummy state for now
        //esp_light_sleep_start(); // DOESNT WORK WITH SERIAL WINDOW
        break;
        
        default:
        break;
    }
    delay(10);
}

void IRAM_ATTR touchInt(){
    if(!touch_lock){
        device_state = S0; // Force into acquisition state when touched
        touch_lock = true; // Don't force this interrupt until acquisition is done
    }
    
    
}