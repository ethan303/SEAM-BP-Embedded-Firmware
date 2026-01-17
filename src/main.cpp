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
WiFiClient espClient; // TCP client
PubSubClient mqtt_client(espClient);

bool wifi_connected = false;
bool mqtt_connected = false;
bool ble_connected = false;
bool wifi_reconn_cooldown = false;
bool mqtt_reconn_cooldown = false;
int32_t wifi_cooldown_count = 0;
int32_t mqtt_cooldown_count = 0;
int32_t ble_cooldown_count = 0;

// Connections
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

    mqtt_client.setServer(broker_id, broker_port);

	pinMode(TEST_LED, OUTPUT);
	pinMode(LED_BUILTIN, OUTPUT);
	digitalWrite(TEST_LED, LOW);
	digitalWrite(LED_BUILTIN, LOW);
    
    wifiInit();
    if(WiFi.status() == WL_CONNECTED){
        mqttInit();
    }
    
	//myECG.begin();

    //myPPG.begin();
	
	for(int i=0; i<20; i++){
		// Flash LED to signal full READY
		digitalWrite(LED_BUILTIN, HIGH);
		delay(50);
		digitalWrite(LED_BUILTIN, LOW);
		delay(50);
	}
	xTaskCreate(task_process, "ProcessingTask", 10240, NULL, 19, &procTask_h);
    xTaskCreatePinnedToCore(task_connections, "ConnectionsTask", 4096, NULL, 15, &connTask_h, 1); // Pin to core 1
  
}

void task_process(void* param){
    for(;;){ 

        //myPPG.update();

        vTaskDelay(pdMS_TO_TICKS(20)); // Wait 20ms before next batch
    }
}

void task_connections(void* param){
    uint8_t TICK = 100; // 100ms
    bool wifi_reconnecting = false;
    bool mqtt_reconnecting = false;

    for(;;){
        // Maintain connections & handle reconnections
        
        // Get states of connections
        wifi_connected = WiFi.status() == WL_CONNECTED;
        mqtt_connected = mqtt_client.connected();

        if(wifi_connected){
            // WiFi connected
            if(wifi_reconnecting){
                // If we were reconnecting earlier, set false
                wifi_reconnecting = false; // signal that we aren't reconnecting anymore
                Serial.printf("WiFi connected!\n");
            }  
        } else {
            // not connected,
            wifi_reconnecting = true; // Signal reconnect
        }
        if(mqtt_connected){
            // MQTT connected
            if(mqtt_reconnecting){
                // If we were reconnecting earlier, set false
                mqtt_reconnecting = false; // signal that we aren't reconnecting anymore
                Serial.printf("MQTT connected!\n");
            }
        } else {
            // not connected,
            mqtt_reconnecting = true; // Signal reconnect
        }

        if(!wifi_connected && wifi_reconnecting){ // WiFi isn't connected, run cooldown and reconnect sequence
            if(wifi_reconn_cooldown){ // Allowing time for WiFi to attempt to connect
                wifi_cooldown_count -= TICK;
                if(wifi_cooldown_count <= 0){
                    wifi_reconn_cooldown = false;
                }
            } else {
                // Cooldown ended, check connection status
                if(WiFi.status() != WL_CONNECTED){
                    // Failed connection, begin another connection sequence
                    Serial.printf("WiFi connection failed, attempting reconnection...\n");
                    WiFi.begin(ssid, password);
                    wifi_cooldown_count = 7000;      // load countdown
                    wifi_reconn_cooldown = true;  // signal giving time for wifi to connect
                }
            }
        } 

        if(!mqtt_connected && wifi_connected && mqtt_reconnecting){
            if(mqtt_reconn_cooldown){ // Allowing time for MQTT to attempt to connect
                mqtt_cooldown_count -= TICK;
                if(mqtt_cooldown_count <= 0){
                    mqtt_reconn_cooldown = false;
                }
            } else {
                // Cooldown ended, check connection status
                if(!mqtt_client.connected()){
                    // Failed connection, begin another connection sequence
                    Serial.printf("MQTT broker connection failed, attempting reconnection...\n");
                    mqtt_client.connect("SEAM-BP Device");
                    mqtt_cooldown_count = 5000;      // load countdown
                    mqtt_reconn_cooldown = true;  // signal giving time for wifi to connect
                }
            }
        }

        

        if(mqtt_connected){
            mqtt_client.loop(); // Client maintenance loop
        }
        

        // Add BLE here later


        vTaskDelay(pdMS_TO_TICKS(TICK));
    }
}

void wifiInit(){
    Serial.printf("Connecting to WiFi...\n");
    WiFi.begin(ssid, password);
    delay(5000);
    if(WiFi.status() != WL_CONNECTED){
        Serial.printf("WiFi failed connection, retrying in 10 seconds...\n");
    } else {
        Serial.printf("WiFi connected!\n");
    }
}

void mqttInit(){
    Serial.printf("Connecting to MQTT broker...\n");
    mqtt_client.connect("SEAM-BP Device");
    delay(2000);
    if(!mqtt_client.connected()){
        Serial.printf("MQTT failed connection, retrying in 5 seconds...\n");
    } else {
        Serial.printf("MQTT connected!\n");
    }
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






