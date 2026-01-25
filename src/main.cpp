#include <Arduino.h>
#include "WiFi.h"
#include "time.h"
#include "../lib/ECG.h"	// include library for ECG
#include "../lib/PPG.h"
#include "FreeRTOS.h"
#include "PubSubClient.h"
#include "../lib/EventManager.h"
#include "../lib/definitions.h"

const char* ntpServer = "pool.ntp.org";

void sendSerial(int32_t wl1, int32_t wl2, int32_t wl3, int32_t wl4, int16_t ecg);
uint8_t msg[SERIAL_LENGTH];

TaskHandle_t procTask_h;
TaskHandle_t connTask_h;
TaskHandle_t debugTask_h;
TaskHandle_t ecgAcqTask_h;
TaskHandle_t managerTask_h;
EventGroupHandle_t sysEvent_h;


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
void ble_init();
void conn_maintain();
void time_sync();

// Interrupt handlers
void IRAM_ATTR ecgRdyISR();


/*------- RTOS Tasks -------*/ 
void task_manager(void*);       // Manages wakeups for events
// -> Event tasks
void task_process(void*);
void task_connections(void*);   // Maintains WiFi, MQTT and BLE connections
void task_data_transmit(void*);
void task_housekeeping(void*);  // Polls battery
void task_ble_advertise(void*);

// -> High priority acquisition tasks
void task_ecg_acquire(void*);       // Awoken by interrupt attached to RDY pin on ADS1219

void task_debug(void*);         // Runs MQTT connection, acquisition and filtering of PPG & ECG signals for debug interface
/*------- --------- -------*/ 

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
    gpio_init();
    time_sync();
    gettimeofday(&(Manager.time), NULL);
    Serial.printf("Current time read from gettimeofday() after syncing: %ds and %dus\n", Manager.time.tv_sec, Manager.time.tv_usec);

    // Attach interrupt on RDY pin on AD8232
    // Attach on pin 5

    Manager.schedule_event(DATA_TRANSMIT, 10000, false);
    Manager.schedule_event(RECONNECTION, 15000, false);

    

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
        sysEvent_h = xEventGroupCreate();
        xTaskCreatePinnedToCore(task_connections, "ConnectionsTask", 4096, NULL, 15, &connTask_h, 1); // Pin to core 1
        xTaskCreate(task_process, "ProcessingTask", 10240, NULL, 18, &procTask_h);
        xTaskCreate(task_housekeeping, "HousekeepingTask", 4096, NULL, 7, NULL);
        xTaskCreate(task_manager, "ManagerTask", 8192, NULL, 6, &managerTask_h); // Init manager last
    #endif
	
  
}

void task_manager(void* param){
    uint64_t time_next_event;
    EventBits_t xBits;
    uint32_t TICKLESS_THRESHOLD_MS = 2000; // Threshold for when kernel puts device in light sleep
    for(;;){

        Manager.handle_scheduled_events(); // Spins up respective RTOS tasks to execute events
        // We may be executing an interrupt for sensor acquisition & running task_processing,
        // so keep that in mind.

        // Before going back to sleep, need to make sure all tasks that involve hardware are done executing
        // we should do this ONLY if an event is longer than our tickless light sleep threshold, which I've selected for 2s for now (will need to play around with this)

        vTaskDelay(pdMS_TO_TICKS(10)); // Give plenty of time for callbacks to set bits

        while(xEventGroupGetBits(sysEvent_h) != 0){ vTaskDelay(pdMS_TO_TICKS(10)); // Allow other tasks to run
        }
        Serial.printf("All tasks managed by task manager complete, checking time for next event...\n");
        
        time_next_event = Manager.get_time_until_next_event();
        Serial.printf("Time for next event: %llu\n", time_next_event);
        if(time_next_event >= TICKLESS_THRESHOLD_MS){ // We have enough time before the next event to go to sleep
            // Power down sensors
            Serial.printf("Powering down sensors and going to \"sleep\"\n");
            vTaskDelay(pdMS_TO_TICKS(time_next_event));
            // Sensor power on!
        } else if(time_next_event <= TICKLESS_THRESHOLD_MS && time_next_event > 0){
            Serial.printf("Not long enough to go asleep, so we'll just stay awake\n");
            vTaskDelay(pdMS_TO_TICKS(time_next_event));
        } else { Serial.printf("Tasks overdue! Relooping task manager!\n"); }// Else, probably 0 or negative, which means we're behind and need to instantly loop and handle events
        
    }
}

void task_process(void* param){
    uint16_t ecg_sample;
    for(;;){
        
        while(1){ // Inner forever loop, ends if ECG LOD is detected or PPG PROX back to normal mode (poll those registers)
            //myPPG.update();
            myECG.update();
            vTaskDelay(pdMS_TO_TICKS(20)); // Wait 20ms before next batch


            // Here, met polling register condition and saw that user is no longer touching bottle
            // set xEventBit to 0 (signal to task_manager that we're done)
            // Also detachInterrupt here!
            // Also break from this inner loop to continue blocking!
        }
    }
}

void task_connections(void* param){
    uint8_t TICK = 100; // 100ms
    bool running = false;
    uint32_t ulNotifyValue;
    uint32_t reconn_timeout = 12000; // Kill the reconnection if it lasts more than 12 seconds
    for(;;){
        ulNotifyValue = ulTaskNotifyTake(pdTRUE, portMAX_DELAY); // BLOCK until woken up by manager

        if(ulNotifyValue == 0){
            Serial.printf("Attempting data transmission...\n");
            // Can't stay connected to MQTT during light sleep, so try connection here
            mqtt_client.connect("SEAM-BP Device");
            delay(2000);
            if(!mqtt_client.connected()){
                Serial.printf("MQTT Broker connection failed... rescheduling transmission\n");
                Manager.schedule_event(DATA_TRANSMIT, 15000, false);
            } else {
                Serial.printf("Transmitting data...\n");
                mqtt_client.disconnect(); // Force disconnect
            }
            xEventGroupClearBits(sysEvent_h, DATA_TRANSMIT_BIT);
        } else if(ulNotifyValue == 1){
            // Inner loop start: conn_maintain requires multiple iterations of this loop, so this
            // will run multiple times, around 70 times max (7s)
            // We'll give it one attempt to reconnect, set a flag to signal working or when it's done
            Serial.printf("Reconnecting...\n");
            uint64_t start_time = millis();
            running = true;
            while(running){
                conn_maintain(); // Maintain connection to WiFi, try and reconnect if disconnected
                running = !wifi_connected; // if wifi connected, end task
                if(millis() - start_time < reconn_timeout){
                    running = (millis() - start_time) < reconn_timeout; // Kill running if taking too long
                }
            }
            if(!wifi_connected){
                Manager.schedule_event(RECONNECTION, 15000, false);
            }
            xEventGroupClearBits(sysEvent_h, RECONNECTION_BIT);
        }
        
    }
}

void task_housekeeping(void* param){
    for(;;){
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY); // BLOCK - wait for task manager notification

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
	pinMode(LED_BUILTIN, OUTPUT);
	digitalWrite(LED_BUILTIN, LOW);
}

void conn_maintain(){
    uint8_t TICK = 100;
    wifi_connected = WiFi.status() == WL_CONNECTED;

    if(wifi_connected){
        // WiFi connected
        if(wifi_reconnecting){
            // If we were reconnecting earlier, set false
            wifi_reconnecting = false; // signal that we aren't reconnecting anymore
        }
    } else {
        // not connected,
        wifi_reconnecting = true; // Signal reconnect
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







