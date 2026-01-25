#include <Arduino.h>
#include "WiFi.h"
#include "time.h"
#include "../lib/ECG.h"	// include library for ECG
#include "../lib/PPG.h"
#include "FreeRTOS.h"
#include "PubSubClient.h"
#include "../lib/EventManager.h"

#define DEBUG 0


// Common I2C bus pins (for both sensors)
#define SDA 3 // Default pins for no argument Wire.begin(), but want to be certain
#define SCL 4
#define I2C_SPEED_FAST 400000

// AD8232 -> ESP32S3 pin definitions
#define SDN 18

// ADS1219 -> ESP32S3 pin definitions
#define RDY 6
#define RST 12
#define ECG_LEN 20 // 20 samples max in fifo

// WiFi Credentials:
#define ssid "ATT9ZCz63e"
#define password "t883ps9wxyub"

// MQTT Credentials:
#define broker_id "10.86.24.213"
#define broker_port 1883

const char* ntpServer = "pool.ntp.org";

void sendSerial(int32_t wl1, int32_t wl2, int32_t wl3, int32_t wl4, int16_t ecg);
uint8_t msg[SERIAL_LENGTH];

TaskHandle_t procTask_h;
TaskHandle_t connTask_h;
TaskHandle_t debugTask_h;
TaskHandle_t ecgAcqTask_h;
TaskHandle_t managerTask_h;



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

void gpio_init();

// Connections
void wifi_init();
void mqtt_init();
void ble_init();
void conn_maintain();
void time_sync();

// Interrupt handlers
void IRAM_ATTR ecgRdyISR();


// RTOS tasks
void task_manager(void*);       // Manages wakeups for events
void task_process(void*);
void task_connections(void*);   // Maintains WiFi, MQTT and BLE connections
void task_data_transmit(void*);
void task_debug(void*);         // Runs MQTT connection, acquisition and filtering of PPG & ECG signals for debug interface
void task_ecg_acquire(void*);       // Awoken by interrupt attached to RDY pin on ADS1219

ECG myECG;
PPG myPPG;
EventManager Manager; // Scheduler class object for maintaining low power and RTOS tasks

char debug_mode;
char ppg_config;

void setup() {
	
	Serial.begin(115200);
	delay(1000);
    
    mqtt_client.setServer(broker_id, broker_port);
    gettimeofday(&(Manager.time), NULL);
    Serial.printf("Current time read from gettimeofday() before syncing: %ds and %dus\n", Manager.time.tv_sec, Manager.time.tv_usec);
    wifi_init();
    if(WiFi.status() == WL_CONNECTED){
        mqtt_init();
    }
    gpio_init();
    time_sync();
    gettimeofday(&(Manager.time), NULL);
    Serial.printf("Current time read from gettimeofday() after syncing: %ds and %dus\n", Manager.time.tv_sec, Manager.time.tv_usec);

    // Attach interrupt on RDY pin on AD8232
    // Attach on pin 5

    Manager.schedule_event(DATA_TRANSMIT, 5000, true);
    // Manager.schedule_event(RECONNECTION, 5000, true);

    

    Wire.begin(SDA, SCL, I2C_SPEED_FAST); // Use fast I2C speed for fast sampling
    //myPPG.begin();
	myECG.begin();
    Wire.setClock(I2C_SPEED_FAST); // Reset the speed if sensor drivers overrode them
	
	for(int i=0; i<20; i++){
		// Flash LED to signal full READY
		digitalWrite(LED_BUILTIN, HIGH);
		delay(20);
		digitalWrite(LED_BUILTIN, LOW);
		delay(20);
	}

    // No matter if it's a debug run , we need ECG acq interrupt & HP task
    // Before attaching interrupt, clear sensor state
    
    xTaskCreate(task_ecg_acquire, "ECGAcqTask", 4096, NULL, 19, &ecgAcqTask_h);
    attachInterrupt(digitalPinToInterrupt(RDY), ecgRdyISR, FALLING); // Active low (attach interrupt after creating task)

    #if DEBUG
        // Make sure connected to MQTT and WiFi for running debug setup
        // Runs a single debug task for handling everything
        xTaskCreate(task_debug, "DebugTask", 4096, NULL, 19, &debugTask_h);
    #else
    // Use non-debug configuration once we've found the ideal PPG setup
        Serial.println("SEAM-BP device online, initializing peripherals...");
        //xTaskCreate(task_process, "ProcessingTask", 10240, NULL, 19, &procTask_h);
        xTaskCreatePinnedToCore(task_connections, "ConnectionsTask", 4096, NULL, 15, &connTask_h, 1); // Pin to core 1
        xTaskCreate(task_manager, "ManagerTask", 4096, NULL, 19, &managerTask_h); // Init manager last
    #endif
	
  
}

void task_manager(void* param){
    for(;;){
        Manager.handle_scheduled_events();
        vTaskDelay(pdMS_TO_TICKS(Manager.next_event_time_ms));
    }
}

void task_process(void* param){
    uint16_t ecg_sample;
    for(;;){
        //myPPG.update();
        myECG.update();
        vTaskDelay(pdMS_TO_TICKS(20)); // Wait 20ms before next batch
    }
}

void task_connections(void* param){
    uint8_t TICK = 100; // 100ms
    bool running = false;
    uint32_t ulNotifyValue;
    for(;;){
        ulNotifyValue = ulTaskNotifyTake(pdTRUE, portMAX_DELAY); // BLOCK until woken up by manager


        Serial.printf("Received notification value: %d\n", ulNotifyValue);
        // Inner loop start: conn_maintain requires multiple iterations of this loop, so this
        // will run multiple times, around 70 times max (7s)
        // We'll give it one attempt to reconnect, set a flag to signal working or when it's done
        running = true;
        while(running){
            conn_maintain(); // Maintain connection, try and reconnect if disconnected
            if(mqtt_connected){
                mqtt_client.loop();
            }
            running = false;
        }

    }
}



void task_ecg_acquire(void* param){
    int32_t ecg_adc_val;
    
    for(;;){
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY); // Block here until awoken by ISR (super fast notify, faster than binary semaphore)
        // Read the ADS1219 here, push to myECG fifo!
        myECG.ads1219.readConversion(); // Read conversion
        ecg_adc_val = myECG.ads1219.getConversionRaw();
        myECG.pushSample(ecg_adc_val);
    }
}

void IRAM_ATTR ecgRdyISR(){
	// Triggers on RDY pin from ADS1219 when I2C (1kSPS)
	BaseType_t xHigherPriorityTaskWoken = pdFALSE;
	vTaskNotifyGiveFromISR(ecgAcqTask_h, &xHigherPriorityTaskWoken);
	portYIELD_FROM_ISR(xHigherPriorityTaskWoken); // Called if acqTask is higher priority
}


void task_debug(void* param){
    // Task that is only awoken to assemble JSON and send over MQTT
    uint64_t start_time;
    for(;;){
        start_time = millis();
        conn_maintain();
        if(mqtt_connected){
            mqtt_client.loop();
        }
        myECG.update();
        // myPPG.update();
        if(myECG.ecg_debug_ready && mqtt_connected){
            // Isolated ECG sending
            myECG.ecg_debug_ready = false;
            // mqtt_client.publish("seambp/uah/debug_ecg", )
        }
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
        //Serial.printf("Total time for task: %d\n", millis() - start_time);
        vTaskDelay(pdMS_TO_TICKS(10));
    } 
}


void wifi_init(){
    Serial.printf("Connecting to WiFi...\n");
    WiFi.begin(ssid, password);
    delay(5000);
    if(WiFi.status() != WL_CONNECTED){
        Serial.printf("WiFi failed connection, retrying in 10 seconds...\n");
    } else {
        Serial.printf("WiFi connected!\n");
    }
}

void mqtt_init(){
    Serial.printf("Connecting to MQTT broker...\n");
    mqtt_client.connect("SEAM-BP Device");
    delay(2000);
    if(!mqtt_client.connected()){
        Serial.printf("MQTT failed connection, retrying in 10s...\n");
        
    } else {
        Serial.printf("MQTT connected!\n");
    }
}

void gpio_init(){
    // Initialize all GPIO peripherals for the device

    // MAX86174A
    // I2C pins initialized in driver
    // Interrupt pin here

    // ADS1219
    pinMode(RDY, INPUT_PULLUP); // (13) Ready pin (attached to interrupt for acquisition)
    pinMode(RST, INPUT); // (12) Reset pin


    // AD8232
    

    // Misc
	pinMode(TEST_LED, OUTPUT);
	pinMode(LED_BUILTIN, OUTPUT);
	digitalWrite(TEST_LED, LOW);
	digitalWrite(LED_BUILTIN, LOW);
}

void conn_maintain(){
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

void time_sync(){
	// Synchronize time
	Serial.print("Getting local time from server...");
	configTime((-5*3600), 0, ntpServer);
	struct tm time_info;
	// 10 retries to get local time from server
	for(int i=0; i<10; i++){
		if(getLocalTime(&time_info)){
			Serial.print("Synced!\n");
			return;
		} else {
			delay(200);
			Serial.print(".");
		}
	}
	Serial.printf("Error: Failed to sync time\n");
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







