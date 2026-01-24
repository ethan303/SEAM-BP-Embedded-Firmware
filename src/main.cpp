#include <Arduino.h>
#include "WiFi.h"
#include "time.h"
#include "../lib/ECG.h"	// include library for ECG
#include "../lib/PPG.h"
#include "FreeRTOS.h"
#include "PubSubClient.h"

#define DEBUG 1

// Common I2C bus pins (for both sensors)
#define SDA 3 // Default pins for no argument Wire.begin(), but want to be certain
#define SCL 4
#define I2C_SPEED_FAST 400000

// AD8232 -> ESP32S3 pin definitions
#define SDN 6

// ADS1219 -> ESP32S3 pin definitions
#define RDY 13
#define RST 12

#define ECG_LEN 20 // 20 samples max in fifo

// WiFi Credentials:
#define ssid "Student5"
#define password "Go Chargers!"

// MQTT Credentials:
#define broker_id "10.86.24.213"
#define broker_port 1883

void sendSerial(int32_t wl1, int32_t wl2, int32_t wl3, int32_t wl4, int16_t ecg);
uint8_t msg[SERIAL_LENGTH];

TaskHandle_t procTask_h;
TaskHandle_t connTask_h;
TaskHandle_t debugTask_h;
TaskHandle_t ecgAcqTask_h;

JsonDocument ppg_debug_json;


// Connection Variables:
WiFiClient espClient; // TCP client
PubSubClient mqtt_client(espClient);

bool wifi_connected = false;
bool mqtt_connected = false;
bool ble_connected = false;
bool wifi_reconn_cooldown = false;
bool mqtt_reconn_cooldown = false;
bool wifi_reconnecting = false;
bool mqtt_reconnecting = false;
int32_t wifi_cooldown_count = 0;
int32_t mqtt_cooldown_count = 0;
int32_t ble_cooldown_count = 0;


// Connections
void wifiInit();
void mqttInit();
void bleInit();
void connMaintain();


void timeSync();


void IRAM_ATTR ecgRdyISR();
void gpioInit();

// RTOS tasks
void task_process(void*);
void task_connections(void*);   // Maintains WiFi, MQTT and BLE connections
void task_debug(void*);         // Runs MQTT connection, acquisition and filtering of PPG & ECG signals for debug interface
void task_ecg_acq(void*);       // Awoken by interrupt attached to RDY pin on ADS1219

ECG myECG;
PPG myPPG;


char debug_mode;
char ppg_config;

void setup() {
	
	Serial.begin(115200);
	delay(1000);
    
    mqtt_client.setServer(broker_id, broker_port);

    gpioInit();
    

    // Attach interrupt on RDY pin on AD8232
    // Attach on pin 5

    wifiInit();
    if(WiFi.status() == WL_CONNECTED){
        mqttInit();
    }

    Wire.begin(SDA, SCL, I2C_SPEED_FAST); // Use fast I2C speed for fast sampling
    myPPG.begin();
	myECG.begin();
    
	
	for(int i=0; i<20; i++){
		// Flash LED to signal full READY
		digitalWrite(LED_BUILTIN, HIGH);
		delay(20);
		digitalWrite(LED_BUILTIN, LOW);
		delay(20);
	}

    // No matter if it's a debug run , we need ECG acq interrupt & HP task
    xTaskCreate(task_ecg_acq, "ECGAcqTask", 1024, NULL, 19, &ecgAcqTask_h);


    #if DEBUG
        // Make sure connected to MQTT and WiFi for running debug setup
        // Runs a single debug task for handling everything
        //xTaskCreate(task_debug, "DebugTask", 4096, NULL, 19, &debugTask_h);
    #else
    // Use non-debug configuration once we've found the ideal PPG setup
        Serial.println("SEAM-BP device online, initializing peripherals...");
        xTaskCreate(task_process, "ProcessingTask", 10240, NULL, 19, &procTask_h);
        xTaskCreatePinnedToCore(task_connections, "ConnectionsTask", 4096, NULL, 15, &connTask_h, 1); // Pin to core 1
    #endif
	
  
}

void task_process(void* param){
    uint16_t ecg_sample;
    for(;;){
        //myPPG.update();

        vTaskDelay(pdMS_TO_TICKS(20)); // Wait 20ms before next batch
    }
}

void task_connections(void* param){
    uint8_t TICK = 100; // 100ms
    
    for(;;){
        // Maintain connections & handle reconnections
        connMaintain();
        
        if(mqtt_connected){
            mqtt_client.loop(); // Client maintenance loop
        }
        
        // Add BLE here later
        vTaskDelay(pdMS_TO_TICKS(TICK));
    }
}

void task_debug(void* param){
    // Task that is only awoken to assemble JSON and send over MQTT

    for(;;){
        connMaintain();
        if(mqtt_connected){
            mqtt_client.loop();
        }

        myECG.update();
        // myPPG.update();
        if(myPPG.ppg_debug_ready && mqtt_connected){
            // Assemble JSON and send
            // Current values in timeslot 0 for LPF output should be it
            myPPG.ppg_debug_ready = false; // Trigger false
            ppg_debug_json["950nm"] = myPPG.wavelengths[0].lpfOutput[0];
            ppg_debug_json["850nm"] = myPPG.wavelengths[1].lpfOutput[0];
            ppg_debug_json["810nm"] = myPPG.wavelengths[2].lpfOutput[0];
            ppg_debug_json["670/770nm"] = myPPG.wavelengths[3].lpfOutput[0];
            String d_data;
            serializeJson(ppg_debug_json, d_data);
            mqtt_client.publish("seambp/uah/debug_ppg", d_data.c_str()); // Need to convert Arduino style string to c_str()
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    
}

void IRAM_ATTR ecgRdyISR(){
	// Triggers on RDY pin from ADS1219 when I2C (1kSPS)
	BaseType_t xHigherPriorityTaskWoken = pdFALSE;
	vTaskNotifyGiveFromISR(ecgAcqTask_h, &xHigherPriorityTaskWoken);
	portYIELD_FROM_ISR(xHigherPriorityTaskWoken); // Called if acqTask is higher priority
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

void gpioInit(){
    // Initialize all GPIO peripherals for the device

    // MAX86174A
    // I2C pins initialized in driver
    // Interrupt pin here

    // ADS1219
    pinMode(RDY, INPUT); // (13) Ready pin (attached to interrupt for acquisition)
    pinMode(RST, INPUT); // (12) Reset pin

    // AD8232
    

    // Misc
	pinMode(TEST_LED, OUTPUT);
	pinMode(LED_BUILTIN, OUTPUT);
	digitalWrite(TEST_LED, LOW);
	digitalWrite(LED_BUILTIN, LOW);
}

void connMaintain(){
    uint8_t TICK = 100;
    wifi_connected = WiFi.status() == WL_CONNECTED;
    mqtt_connected = mqtt_client.connected();

    if(wifi_connected){
        // WiFi connected
        if(wifi_reconnecting){
            // If we were reconnecting earlier, set false
            wifi_reconnecting = false; // signal that we aren't reconnecting anymore
            //Serial.printf("WiFi connected!\n");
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
            //Serial.printf("MQTT connected!\n");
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
                //Serial.printf("WiFi connection failed, attempting reconnection...\n");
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
                //Serial.printf("MQTT broker connection failed, attempting reconnection...\n");
                mqtt_client.connect("SEAM-BP Device");
                mqtt_cooldown_count = 5000;      // load countdown
                mqtt_reconn_cooldown = true;  // signal giving time for wifi to connect
            }
        }
    }
}


void sendSerial(int32_t wl1, int32_t wl2, int32_t wl3, int32_t wl4, int16_t ecg){
  msg[0] = 0x55; // Header


  msg[1] = (uint8_t)(wl1 & 0xFF);
  msg[2] = (uint8_t)((wl1 >> 8) & 0xFF);
  msg[3] = (uint8_t)((wl1 >> 16) & 0xFF);
  msg[4] = (uint8_t)((wl1 >> 24) & 0xFF);

  msg[5] = (uint8_t)((wl2 & 0xFF));
  msg[6] = (uint8_t)((wl2 >> 8) & 0xFF);
  msg[7] = (uint8_t)((wl2 >> 16) & 0xFF);
  msg[8] = (uint8_t)((wl2 >> 24) & 0xFF);

  msg[9] = (uint8_t)((wl3 & 0xFF));
  msg[10] = (uint8_t)((wl3 >> 8) & 0xFF);
  msg[11] = (uint8_t)((wl3 >> 16) & 0xFF);
  msg[12] = (uint8_t)((wl3 >> 24) & 0xFF);

  msg[13] = (uint8_t)((wl4 & 0xFF));
  msg[14] = (uint8_t)((wl4 >> 8) & 0xFF);
  msg[15] = (uint8_t)((wl4 >> 16) & 0xFF);
  msg[16] = (uint8_t)((wl4 >> 24) & 0xFF);

  msg[17] = (uint8_t)((ecg & 0xFF));
  msg[18] = (uint8_t)((ecg >> 8) & 0xFF);
  


  msg[SERIAL_LENGTH-1] = msg[1];
  for(int i=2; i<SERIAL_LENGTH-1; i++){
    msg[SERIAL_LENGTH-1] = (byte) (msg[SERIAL_LENGTH-1] + msg[i]);
  }
  Serial.write(msg, SERIAL_LENGTH);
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






