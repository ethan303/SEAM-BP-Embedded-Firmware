#include <Arduino.h>
#include "WiFi.h"
#include "time.h"
#include "../lib/ECG.h"	// include library for ECG
#include "../lib/PPG.h"
#include "FreeRTOS.h"
#include "PubSubClient.h"

#define DEBUG 1
#define TEST_LED 11

// WiFi Credentials:
#define ssid "Casa de Willis"
#define password ""

// MQTT Credentials:
#define broker_id "192.168.30.119"
#define broker_port 1883

void sendSerialECG(uint32_t timestamp, int32_t bpf_filt, int32_t raw, int32_t integrated, int32_t marked);
uint8_t msg[SERIAL_LENGTH];

TaskHandle_t procTask_h;
TaskHandle_t connTask_h;

// Connection Variables:
bool wifi_connected = false;
bool mqtt_connected = false;
bool ble_connected = false;
uint32_t wifi_retry_tick = 0;
uint32_t mqtt_retry_tick = 0;
uint32_t ble_retry_tick = 0;

// Connection initialization
void wifiInit();
void mqttInit();
void bleInit();

void timeSync();
void IRAM_ATTR ecgAcquireISR();
void task_process(void*);
void task_connections(void*); // Maintains WiFi, MQTT and BLE connections


ECG myECG;
PPG myPPG;

char debug_mode;
char ppg_config;

void setup() {
	
	Serial.begin(115200);
	delay(5000);
    #if DEBUG
        Serial.print("Debug mode activated, please enter 'p' or 'f' for Plotting or Feature printing: ");
        bool done = false;
        while(!done){
            
                debug_mode = 'p';
                switch(debug_mode){
                    case 'p':
                        Serial.println("\nEntering serial plotting mode...");
                        done = true;
                    break;

                    case 'f':
                        Serial.println("\nEntering feature mode...");
                        done = true;
                    break;

                    default:
                        Serial.print("\nUnknown input for debug mode, please try again: ");
                    break;
                }
        }
    #else
    // Use non-debug configuration once we've found the ideal PPG setup
        Serial.println("SEAM-BP device online, initializing peripherals...");
    #endif
	
	pinMode(TEST_LED, OUTPUT);
	pinMode(LED_BUILTIN, OUTPUT);
	digitalWrite(TEST_LED, LOW);
	digitalWrite(LED_BUILTIN, LOW);
    
    wifi_init();
    if(WiFi.status() == WL_CONNECTED){
        mqtt_init();
    }
    
	//myECG.begin();

    myPPG.begin();
	
	for(int i=0; i<20; i++){
		// Flash LED to signal full READY
		digitalWrite(LED_BUILTIN, HIGH);
		delay(50);
		digitalWrite(LED_BUILTIN, LOW);
		delay(50);
	}
	xTaskCreate(task_process, "ProcessingTask", 10240, NULL, 19, &procTask_h);
    xTaskCreatePinnedToCore(task_connections, "ConnectionsTask", 10240, NULL, 15, &connTask_h, 1); // Pin to core 1
  
}

void task_process(void* param){
    for(;;){ 

        myPPG.update();

        vTaskDelay(pdMS_TO_TICKS(20)); // Wait 20ms before next batch
    }
}

void task_connections(void* param){
    for(;;){

        if(WiFi.status() != WL_CONNECTED){
            Serial.println("WiFi not connected!");
        }

        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

void wifi_init(){
    WiFi.begin(ssid, password);
    while(WiFi.status() != WL_CONNECTED){
        digitalWrite(LED_BUILTIN, HIGH);
        delay(500);
        digitalWrite(LED_BUILTIN, LOW);
        delay(500);
    }
}

void mqtt_init(){
    client.setServer(broker_id, broker_port);
    client.connect
}

void loop() { /* NOTHING HERE, RTOS SCHEDULER HANDLES */}

// void IRAM_ATTR timingISR(){ // ISR for handling timing
// 	digitalWrite(TEST_LED, led_state); // Just blink for now to test timer ISR execution timing
// 	led_state = !led_state;
// 	if(current_time.ms >= 1000){
// 		current_time.ms = current_time.ms % 1000;
// 		current_time.sec++;
// 		show_time = true;
// 		if(current_time.sec >= 60){
// 			current_time.sec = current_time.sec % 60;
// 			current_time.min++;
// 			if(current_time.min >= 60){
// 				current_time.min = current_time.min % 60;
// 				current_time.hour++; // Plan to sync every hour or so, so this is fine
// 			}

// 		}
// 	}

// 	// Also set check_ppg flag to check ppg & ecg fifo
// 	current_time.ms += 20;
// }






