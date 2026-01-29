#include <Arduino.h>
#include "WiFi.h"
#include "NimBLEDevice.h"
#include "time.h"
#include "../lib/ECG.h"	// include library for ECG
#include "../lib/PPG.h"
#include "FreeRTOS.h"
#include "PubSubClient.h"
#include "../lib/EventManager.h"
#include "../lib/definitions.h"
#include "Adafruit_MAX1704X.h"
#include "../lib/ble_callbacks.h"
#include <esp_pm.h>

const char* ntpServer = "pool.ntp.org";


uint8_t msg[SERIAL_LENGTH];

TaskHandle_t procTask_h;
TaskHandle_t connTask_h;
TaskHandle_t debugTask_h;
TaskHandle_t ecgAcqTask_h;
TaskHandle_t managerTask_h;
TaskHandle_t housekeepTask_h;
EventGroupHandle_t sysEvent_h;
QueueHandle_t eventReq_h;
QueueHandle_t connWork_h;
QueueHandle_t ecgQueue_h;
SemaphoreHandle_t i2c_lock;

JsonDocument ppg_debug_json;
JsonDocument ecg_debug_json;

esp_pm_config_esp32s3_t pm_config = {
    .max_freq_mhz = 80,
    .min_freq_mhz = 40,
    .light_sleep_enable = true
};

// Connection Variables:
WiFiClient espClient; // TCP client
PubSubClient mqtt_client(espClient);

bool wifi_connected = false;
bool mqtt_connected = false;
bool wifi_reconn_cooldown = false;
bool mqtt_reconn_cooldown = false;
bool wifi_reconnecting = false;
bool mqtt_reconnecting = false;
int32_t wifi_cooldown_count = 0;
int32_t mqtt_cooldown_count = 0;
int32_t ble_cooldown_count = 0;
uint32_t last_wake_time = 0;
// BLE Definitions
extern bool ble_connected;
NimBLEServer* ble_server = nullptr;
NimBLECharacteristic* HrChar = nullptr;
NimBLECharacteristic* HrvChar = nullptr;
NimBLEAdvertising* advertising = nullptr;
NimBLEService* battery_service = nullptr;
NimBLEService* health_service = nullptr;
NimBLECharacteristic* BattChar = nullptr;

ECG myECG;
PPG myPPG;
EventManager Manager; // Scheduler class object for maintaining low power and RTOS tasks
struct event {
    eventType type;
    uint64_t scheduled_time_ms; // Time in milliseconds when the event is scheduled
    const char* description;
    void (EventManager::*callback)(); // Function to call when the event is handled
    bool periodic;
    uint32_t period_ms;
};

Adafruit_MAX17048 battery_monitor;

char debug_mode;
char ppg_config;

void sendSerial(int32_t wl1, int32_t wl2, int32_t wl3, int32_t ecg);

void gpio_init();

// Connections
void wifi_init();
void ble_init();
void conn_maintain();
void time_sync();

// ECG & ADS1219 power management
void ecg_wakeup();
void ecg_sleep();

// Interrupt handlers
void IRAM_ATTR ecgRdyISR();
void IRAM_ATTR ecgWakeISR();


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



void setup() {
	
	Serial.begin(460800);
	delay(1000);
    
    mqtt_client.setServer(broker_id, broker_port);
    wifi_init();
    ble_init();
    gpio_init();
    time_sync();
    gettimeofday(&(Manager.time), NULL);


    #if SLEEP
        esp_pm_configure(&pm_config); // Enable automatic light sleep
    #endif
    
    Wire.begin(SDA, SCL, I2C_SPEED_FAST); // Use fast I2C speed for fast sampling
    myPPG.begin();
	myECG.begin();
    if(!battery_monitor.begin()){
        // Error, battery not connected
        Serial.printf("SETUP: Battery not connected!\n");
    } else {
        Serial.printf("SETUP: Battery monitor online!\n");
    }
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
    connWork_h = xQueueCreate(5, sizeof(uint8_t));
    eventReq_h = xQueueCreate(20, sizeof(event));
    ecgQueue_h = xQueueCreate(30, sizeof(int32_t));
    i2c_lock = xSemaphoreCreateMutex();
    xTaskCreate(task_ecg_acquire, "ECGAcqTask", 4096, NULL, 19, &ecgAcqTask_h);

    #if DEBUG
        // Make sure connected to MQTT and WiFi for running debug setup
        // Runs a single debug task for handling everything
        xTaskCreate(task_debug, "DebugTask", 4096, NULL, 15, &debugTask_h);
        attachInterrupt(digitalPinToInterrupt(PIN_RDY), ecgRdyISR, FALLING); // Active low (attach interrupt after creating task)
    #else
    // Use non-debug configuration once we've found the ideal PPG setup
        Serial.println("SETUP: SEAM-BP device online, initializing peripherals...");
        sysEvent_h = xEventGroupCreate();
        xTaskCreatePinnedToCore(task_connections, "ConnectionsTask", 4096, NULL, 15, &connTask_h, 1); // Pin to core 1
        xTaskCreate(task_process, "ProcessingTask", 10240, NULL, 18, &procTask_h);
        xTaskCreate(task_housekeeping, "HousekeepingTask", 4096, NULL, 7, &housekeepTask_h);
        xTaskCreate(task_manager, "ManagerTask", 8192, NULL, 6, &managerTask_h); // Init manager last

        attachInterrupt(digitalPinToInterrupt(PIN_LOP), ecgWakeISR, FALLING);
        attachInterrupt(digitalPinToInterrupt(PIN_LON), ecgWakeISR, FALLING);

        Manager.schedule_event(HOUSEKEEPING, 2000, true);
    #endif
	
  
}

void task_manager(void* param){
    int64_t time_next_event;
    EventBits_t xBits;
    uint32_t TICKLESS_THRESHOLD_MS = 2000; // Threshold for when kernel puts device in light sleep
    event requested_event;
    for(;;){
        Serial.printf("TASK MANAGER: Event wake up, Handling scheduled events...\n");
        digitalWrite(LED_BUILTIN, HIGH);
        Manager.handle_scheduled_events(); // Spins up respective RTOS tasks to execute events

        // Before going back to sleep, need to make sure all tasks that involve hardware are done executing
        // we should do this ONLY if an event is longer than our tickless light sleep threshold, which I've selected for 2s for now (will need to play around with this)

        vTaskDelay(pdMS_TO_TICKS(10)); // Give plenty of time for callbacks to set bits

        while(xEventGroupGetBits(sysEvent_h) != 0){ // Wait for all running tasks to end
            //Serial.printf("TASK MANAGER: Waiting for tasks to finish running...\n");
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        while(xQueueReceive(eventReq_h, &requested_event, 10)){ // Schedule any events that were requested by tasks after everything is done
            Manager.schedule_event(requested_event.type, requested_event.period_ms, requested_event.periodic);
        }
        Serial.printf("TASK MANAGER: All tasks managed by task manager complete, checking time for next event...\n");
        
        time_next_event = Manager.get_time_until_next_event();
        if(time_next_event >= TICKLESS_THRESHOLD_MS){ // We have enough time before the next event to go to sleep
            Serial.printf("TASK MANAGER: Powering down sensors and going to \"sleep\"\n\n\n");
            digitalWrite(LED_BUILTIN, LOW);
            #if SLEEP
                esp_sleep_enable_timer_wakeup(time_next_event*1000); // Convert to us
                esp_light_sleep_start();
            #endif
            vTaskDelay(pdMS_TO_TICKS(time_next_event));
        } else if(time_next_event <= TICKLESS_THRESHOLD_MS && time_next_event > 0){
            Serial.printf("TASK MANAGER: Not long enough to go asleep, so we'll just stay awake\n\n");
            digitalWrite(LED_BUILTIN, LOW);
            #if SLEEP
                esp_sleep_enable_timer_wakeup(time_next_event*1000); // Convert to us
                esp_light_sleep_start();
            #endif
            vTaskDelay(pdMS_TO_TICKS(time_next_event));
        } else { 
            Serial.printf("TASK MANAGER: Tasks overdue! Relooping task manager!\n");  
        } // Else, probably 0 or negative, which means we're behind and need to instantly loop and handle events
    }
}

void task_process(void* param){
    int32_t ecg_sample;
    
    for(;;){
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);        // Notifed by wake ISR, not the task_manager

        // Debounce to see if this was an actual touch
        vTaskDelay(250);
        if(digitalRead(PIN_LOP) || digitalRead(PIN_LON)){ continue; }// Kill this iteration if either are high (not touching)
        digitalWrite(LED_BUILTIN, HIGH);
        xEventGroupSetBits(sysEvent_h, PROCESSING_BIT); // Let task_manager know we're running and to wait on us
        ecg_wakeup(); // Powers on ECG
        //Serial.printf("PROCESSING: Processing wake-up, acquiring and running sensors...\n");
        while(1){ // Inner forever loop, ends if ECG LOD is detected or PPG PROX back to normal mode (poll those registers)
            //myPPG.update();

            while(xQueueReceive(ecgQueue_h, &ecg_sample, 0)){ // Process ECG sample by sample
                myECG.update(ecg_sample);
            }
            
            vTaskDelay(pdMS_TO_TICKS(10)); // Wait 10ms before next batch

            // Here, met polling register condition and saw that user is no longer touching bottle
            // set xEventBit to 0 (signal to task_manager that we're done)
            // Also break from this inner loop to continue blocking!
            if(digitalRead(PIN_LOP) || digitalRead(PIN_LON)){
                // If one high, user stopped touching, debounce and check again
                vTaskDelay(250);
                if(digitalRead(PIN_LOP) || digitalRead(PIN_LON)){
                    break;
                }
            }
        }
        // Here, notify that we're done
        ecg_sleep();
        xQueueReset(ecgQueue_h); // Flush ECG queue
        digitalWrite(LED_BUILTIN, LOW);
        xEventGroupClearBits(sysEvent_h, PROCESSING_BIT);
        
    }
}

void task_connections(void* param){
    uint8_t TICK = 100; // 100ms
    bool running = false;
    uint32_t ulNotifyValue;
    uint32_t reconn_timeout = 12000; // Kill the reconnection if it lasts more than 12 seconds
    event req_event;
    uint8_t connWork_val;
    for(;;){
        if(xQueueReceive(connWork_h, &connWork_val, portMAX_DELAY)){ // Block here
            Serial.printf("CONNECTIONS: Task manager sent jobs in connWork queue, with value: %d\n", connWork_val);
            if(connWork_val == 0){
                Serial.printf("CONNECTIONS: Attempting data transmission...\n");
                // Can't stay connected to MQTT during light sleep, so try connection here
                mqtt_client.connect("SEAM-BP Device");
                delay(2000);
                if(!mqtt_client.connected()){
                    Serial.printf("CONNECTIONS: MQTT Broker connection failed... rescheduling transmission\n");
                    req_event.type = DATA_TRANSMIT;
                    req_event.periodic = false;
                    req_event.period_ms = 25000;
                    xQueueSend(eventReq_h, &req_event, 0);
                } else {
                    Serial.printf("CONNECTIONS: Transmitting data...\n");
                    mqtt_client.disconnect(); // Force disconnect
                }
                xEventGroupClearBits(sysEvent_h, DATA_TRANSMIT_BIT);
            } else if(connWork_val == 1){
                // Inner loop start: conn_maintain requires multiple iterations of this loop, so this
                // will run multiple times, around 70 times max (7s)
                // We'll give it one attempt to reconnect, set a flag to signal working or when it's done
                Serial.printf("CONNECTIONS: Reconnecting...\n");
                uint64_t start_time = millis();
                running = true;
                while(running){
                    conn_maintain(); // Maintain connection to WiFi, try and reconnect if disconnected
                    if(wifi_connected){
                        break;
                    }
                    running = (millis() - start_time) < reconn_timeout; // Kill running if taking too long
                    vTaskDelay(pdMS_TO_TICKS(30)); // Yield to other tasks while this loop is running
                }
                if(!wifi_connected){
                    req_event.type = RECONNECTION;
                    req_event.periodic = false;
                    req_event.period_ms = 15000;
                    xQueueSend(eventReq_h, &req_event, 0);
                }
                xEventGroupClearBits(sysEvent_h, RECONNECTION_BIT);
            }
        }  
    }
}

void task_housekeeping(void* param){
    float battery_level;
    bool ble_notify_status;
    bool alert_battery;
    for(;;){
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY); // BLOCK - wait for task manager notification

        xSemaphoreTake(i2c_lock, portMAX_DELAY); // BLOCK - wait for i2c bus to be available
        if(battery_monitor.isDeviceReady()){
            // If battery connected and ready, sample battery level
            battery_level = (battery_monitor.cellPercent() > 100) ? 100 : battery_monitor.cellPercent(); // rail at 100%
            //Serial.printf("HOUSEKEEPING: Battery level: %f\n", battery_level);
            if(battery_level < 25.0f){
                //Serial.printf("HOUSEKEEPING: Low battery! Please charge the SEAM-BP device\n");
                alert_battery = true;
            } else {
                alert_battery = false;
            }
            
        } else {
            //Serial.printf("HOUSEKEEPING: ERROR -> MAX17048 not connected\n");
        }
        xSemaphoreGive(i2c_lock);

        if(ble_connected){ // Add alert_battery here later
            BattChar->setValue((uint8_t)battery_level);
            ble_notify_status = BattChar->notify();
            if(!ble_notify_status){
                //Serial.printf("HOUSEKEEPING: BLE -> Unable to notify\n");
            } else {
                //Serial.printf("HOUSEKEEPING: BLE -> Battery alert notified \n");
            }
        } else {
            //Serial.printf("HOUSEKEEPING: BATTERY ALERT FAIL -> BLE not connected\n");
        }
        xEventGroupClearBits(sysEvent_h, HOUSEKEEPING_BIT);
    }
}

void task_ecg_acquire(void* param){
    int32_t ecg_adc_val;
    for(;;){
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY); // Block here until awoken by ISR (super fast notify, faster than binary semaphore)
        // Read the ADS1219 here, push to myECG fifo!
        xSemaphoreTake(i2c_lock, portMAX_DELAY); // BLOCK - wait for i2c bus to be available
        myECG.ads1219.readConversion(); // Read conversion
        ecg_adc_val = myECG.ads1219.getConversionRaw();
        xSemaphoreGive(i2c_lock);
        xQueueSend(ecgQueue_h, &ecg_adc_val, 0);
    }
}

void IRAM_ATTR ecgRdyISR(){
	// Triggers on RDY pin from ADS1219 when I2C (1kSPS)
	BaseType_t xHigherPriorityTaskWoken = pdFALSE;
	vTaskNotifyGiveFromISR(ecgAcqTask_h, &xHigherPriorityTaskWoken);
	portYIELD_FROM_ISR(xHigherPriorityTaskWoken); // Called if acqTask is higher priority
}

void IRAM_ATTR ecgWakeISR(){

    if(!digitalRead(PIN_LOP) && !digitalRead(PIN_LON)){

        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        vTaskNotifyGiveFromISR(procTask_h, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken); // Called if acqTask is higher priority
    }
    
}


void task_debug(void* param){
    // Task that is only awoken to assemble JSON and send over MQTT
    uint64_t start_time;
    int32_t ecg_sample;
    int32_t temp_ecg_buf[50];
    uint16_t k = 0;
    for(;;){
        start_time = millis();
        conn_maintain();
        if(mqtt_connected){
            mqtt_client.loop();
        }
        
        // Handle ECG
        while(xQueueReceive(ecgQueue_h, &ecg_sample, 0)){ // Process ECG sample by sample
            myECG.update(ecg_sample);
            JsonArray data_arr = ecg_debug_json.createNestedArray("ECG");
            // We do the below code to buffer available samples into a temp_buf for sending to mqtt
            if(myECG.pt_samp_ready){
                myECG.pt_samp_ready = false;
                //Serial.printf("ECG Timestamp: %d\n",(float)myECG.nsamp_pt*(1/100));
                ecg_debug_json["ECG timestamp (ms)"] = (float)myECG.nsamp_pt*(float)(1/200.0f)*1000.0f;
                ecg_debug_json["ECG"] = myECG.pt_sample;
                String ecg_data;
                serializeJson(ecg_debug_json, ecg_data);
                mqtt_client.publish("seambp/uah/debug_ecg", ecg_data.c_str());
                myECG.ecg_debug_ready = true;
            }
        }   

        // Handle PPG
        myPPG.update();
        if(myPPG.ppg_debug_ready && mqtt_connected){
            // Assemble JSON and send
            // Current values in timeslot 0 for LPF output should be it
            myPPG.ppg_debug_ready = false; // Trigger false
            //Serial.printf("PPG Timestamp: %d\n",(float)myPPG.nsamp_ppg*(1/100));
            ppg_debug_json["PPG timestamp (ms)"] = (float)myPPG.nsamp_ppg*(1/100.0f)*1000.0f;
            ppg_debug_json["950nm"] = myPPG.wavelengths[0].lpfOutput[0];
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
    Serial.printf("SETUP: Connecting to WiFi...\n");
    WiFi.begin(ssid, password);
    delay(5000);
    if(WiFi.status() != WL_CONNECTED){
        Serial.printf("SETUP: WiFi failed connection, retrying in 10 seconds...\n");
    } else {
        Serial.printf("SETUP: WiFi connected!\n");
        
        #if DEBUG
            mqtt_client.connect("SEAM-BP Device");
            delay(2000);
            while(!mqtt_client.connected()){
                mqtt_client.connect("SEAM-BP Device");
                delay(3000);
                Serial.printf("SETUP: Failed to connect to MQTT broker, retrying...\n");
            }
            Serial.printf("SETUP: MQTT connected!\n");
            mqtt_connected = true;
        #endif
    }
}

void ble_init(){
    Serial.printf("SETUP: Initializing BLE core...\n");
    NimBLEDevice::init("SEAM-BP Device");
    ble_server = NimBLEDevice::createServer();
    ble_server->setCallbacks(new SEAMBPServerCallbacks());

    // Make battery service
    battery_service = ble_server->createService("180F");
    BattChar = battery_service->createCharacteristic(
        "2A19",
        NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY
    );
    BattChar->setValue("Testing value 1");
    battery_service->start();

    // Make HR/HRV service
    health_service = ble_server->createService(SERVICE_UUID);
    // Heart Rate characteristic (notify)
    HrChar = health_service->createCharacteristic(
        HR_CHAR_UUID,
        NIMBLE_PROPERTY::NOTIFY | NIMBLE_PROPERTY::READ
    );
    // Heart Rate Variability characteristic (notify)
    HrvChar = health_service->createCharacteristic(
        HRV_CHAR_UUID,
        NIMBLE_PROPERTY::NOTIFY | NIMBLE_PROPERTY::READ
    );
    health_service->start();

    advertising = NimBLEDevice::getAdvertising();
    advertising->setName("SEAM-BP Device");
    advertising->addServiceUUID(battery_service->getUUID());
    advertising->addServiceUUID(SERVICE_UUID);
    advertising->enableScanResponse(true); // Disable since battery powered?
    advertising->setMinInterval(200);
    advertising->setMaxInterval(400);
    advertising->start();
    Serial.printf("SETUP: BLE initialized, advertising started\n");
}


void gpio_init(){
    // Initialize all GPIO peripherals for the device

    // MAX86174A
    // I2C pins initialized in driver
    // Interrupt pin here

    // ADS1219
    
    pinMode(PIN_RDY, INPUT_PULLUP); // (13) Ready pin (attached to interrupt for acquisition)

    // AD8232
    #if SLEEP
        esp_sleep_enable_ext0_wakeup((gpio_num_t)PIN_LOP, 0); // Trigger on LOW
        esp_sleep_enable_ext0_wakeup((gpio_num_t)PIN_LON, 0); // Trigger on LOW
    #endif
    pinMode(PIN_LOP, INPUT); // Lead off pins
    pinMode(PIN_LON, INPUT);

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
	Serial.print("SETUP: Getting local time from server...");
	configTime((-5*3600), 0, ntpServer);
	struct tm time_info;
	// 10 retries to get local time from server
	for(int i=0; i<10; i++){
		if(getLocalTime(&time_info)){
			Serial.print("SETUP: Synced!\n");
			return;
		} else {
			delay(200);
			Serial.print(".");
		}
	}
	Serial.printf("SETUP: ERROR -> Failed to sync time\n");
}

void ecg_wakeup(){
    xSemaphoreTake(i2c_lock, portMAX_DELAY); // BLOCK - wait for i2c bus to be available
    attachInterrupt(digitalPinToInterrupt(PIN_RDY), ecgRdyISR, FALLING); // Attach interrupt again
    myECG.ads1219.startSync(); // Wake up ADS1219 and start conversions
    //Serial.printf("PROCESSING: Powering up ADS1219's conversions\n");
    xSemaphoreGive(i2c_lock);
}

void ecg_sleep(){
    xSemaphoreTake(i2c_lock, portMAX_DELAY); // BLOCK - wait for i2c bus to be available
    myECG.ads1219.powerDown();
    //detachInterrupt(digitalPinToInterrupt(PIN_RDY)); // Detach RDY interrupt
    //Serial.printf("PROCESSING: Powering down ADS1219's conversions\n");
    xSemaphoreGive(i2c_lock);
}

void sendSerial(int32_t wl1, int32_t wl2, int32_t wl3, int32_t ecg){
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

  msg[13] = (uint8_t)((ecg & 0xFF));
  msg[14] = (uint8_t)((ecg >> 8) & 0xFF);
  msg[15] = (uint8_t)((ecg >> 16) & 0xFF);
  msg[16] = (uint8_t)((ecg >> 24) & 0xFF);


  msg[SERIAL_LENGTH-1] = msg[1];
  for(int i=2; i<SERIAL_LENGTH-1; i++){
    msg[SERIAL_LENGTH-1] = (byte) (msg[SERIAL_LENGTH-1] + msg[i]);
  }
  Serial.write(msg, SERIAL_LENGTH);
}

void loop() { /* NOTHING HERE, RTOS SCHEDULER HANDLES */}







