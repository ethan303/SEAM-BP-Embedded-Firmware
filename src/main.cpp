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

#define DEBUG 1
#define DEBUG_SERIAL 2  // set to 2 for serial sends, set to anything else for MQTT

// AD8232 -> ESP32S3 pin definitions
#define LO_N 10
#define LO_P 9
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
const char* ntpServer = "pool.ntp.org";

uint8_t msg[SERIAL_LENGTH];

TaskHandle_t procTask_h;
TaskHandle_t transmitTask_h;
TaskHandle_t debugTask_h;
TaskHandle_t ecgAcqTask_h;
TaskHandle_t managerTask_h;
TaskHandle_t housekeepTask_h;
TaskHandle_t bleTask_h;
EventGroupHandle_t sysEvent_h;
QueueHandle_t eventReq_h;
QueueHandle_t ecgQueue_h;
QueueHandle_t bleQueue_h;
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

// ECG
volatile uint32_t fifo_size = 0;
uint16_t ecg_fifo[ECG_LEN];
volatile int32_t fifo_head = 0;
volatile int32_t fifo_tail = 0;
hw_timer_t* ecg_timer = NULL;

// PPG 
MAX86174* ppg_sensor;

// ECG FIFO functions
bool getSample(uint16_t& sample);
void pushSample(uint16_t sample);

// Connections
void wifiInit();
void mqttInit();
void bleInit();
void connMaintain();


void timeSync();


void IRAM_ATTR ecgTimerAcq();

// RTOS tasks
void task_process(void*);
void task_connections(void*);   // Maintains WiFi, MQTT and BLE connections
void task_debug(void*);         // Runs MQTT connection, acquisition and filtering of PPG & ECG signals for debug interface
void task_ecg_acq(void*);       // Awoken by interrupt attached to RDY pin on ADS1219

ECG myECG;
PPG myPPG1(0);          // 950nm
PPG myPPG2(1);          // 810nm
PPG myPPG3(2);          // 670/770nm
ppg_sample raw_sample;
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
uint16_t curr_conn_handle;

ECG myECG;
PPG myPPG;
enum ble_packet_type{
    BLE_ECG,
    BLE_HK
};
EventManager Manager; // Scheduler class object for maintaining low power and RTOS tasks
struct event {
    eventType type;
    uint64_t scheduled_time_ms; // Time in milliseconds when the event is scheduled
    const char* description;
    void (EventManager::*callback)(); // Function to call when the event is handled
    bool periodic;
    uint32_t period_ms;
};

struct ble_packet {
    enum ble_packet_type packet_type;
    float hrv;
    int32_t hr;
    float battery_level;
};

Adafruit_MAX17048 battery_monitor;

char debug_mode;
char ppg_config;

void sendSerial(int32_t wl1, int32_t wl2, int32_t wl3, int32_t ecg);

void gpio_init();

// Connections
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
void task_data_transmit(void*);
void task_housekeeping(void*);  // Polls battery
void task_ble(void*);

// -> High priority acquisition tasks
void task_ecg_acquire(void*);       // Awoken by interrupt attached to RDY pin on ADS1219

// -> Debug task
void task_debug(void*);         // Runs MQTT connection, acquisition and filtering of PPG & ECG signals for debug interface
/*------- --------- -------*/ 



void setup(){
	
	Serial.begin(460800);
	delay(1000);
    
    mqtt_client.setServer(broker_id, broker_port);
    ble_init();
    gpio_init();
    configTime((-5*3600), 0, ntpServer);
    gettimeofday(&(Manager.time), NULL);

    // NEED A BLE SETUP MODE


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
    bleQueue_h = xQueueCreate(20, sizeof(ble_packet));
    eventReq_h = xQueueCreate(20, sizeof(event));
    ecgQueue_h = xQueueCreate(30, sizeof(int32_t));
    i2c_lock = xSemaphoreCreateMutex();
    xTaskCreate(task_ecg_acquire, "ECGAcqTask", 4096, NULL, 19, &ecgAcqTask_h);

    #if DEBUG
        // Make sure connected to MQTT and WiFi for running debug setup
        // Runs a single debug task for handling everything
        WiFi.begin(ssid, password);
        Serial.print("SETUP: Connecting to WiFi.");
        while (WiFi.status() != WL_CONNECTED) {
            delay(500);
            Serial.print(".");
        }
        Serial.printf("\nSETUP: WiFi connected! IP address: %s\n", WiFi.localIP().toString().c_str());
        mqtt_client.connect("SEAM-BP-DebugClient");
        delay(2000);
        if(mqtt_client.connected()){
            Serial.printf("SETUP: Connected to MQTT broker at %s\n", broker_id);
        } else {
            Serial.printf("SETUP: Failed to connect to MQTT broker at %s\n", broker_id);
        }
        Serial.println("SETUP: SEAM-BP DEBUG device online, initializing peripherals...");
        xTaskCreate(task_debug, "DebugTask", 4096, NULL, 15, &debugTask_h);
        attachInterrupt(digitalPinToInterrupt(PIN_RDY), ecgRdyISR, FALLING); // Active low (attach interrupt after creating task)
    #else
    // Use non-debug configuration once we've found the ideal PPG setup
        Serial.println("SETUP: SEAM-BP device online, initializing peripherals...");
        sysEvent_h = xEventGroupCreate();
        xTaskCreatePinnedToCore(task_data_transmit, "DataTransmitTask", 4096, NULL, 15, &transmitTask_h, 1); // Pin to core 1
        xTaskCreatePinnedToCore(task_ble, "BLETask", 4096, NULL, 16, &bleTask_h, 1); // Pin to core 1
        xTaskCreate(task_process, "ProcessingTask", 10240, NULL, 18, &procTask_h);
        xTaskCreate(task_housekeeping, "HousekeepingTask", 10240, NULL, 7, &housekeepTask_h);
        xTaskCreate(task_manager, "ManagerTask", 8192, NULL, 6, &managerTask_h); // Init manager last

        attachInterrupt(digitalPinToInterrupt(PIN_LOP), ecgWakeISR, FALLING);
        attachInterrupt(digitalPinToInterrupt(PIN_LON), ecgWakeISR, FALLING);

        Manager.schedule_event(HOUSEKEEPING, 20000, true);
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
        xTaskNotifyGive(bleTask_h);
        ecg_wakeup(); // Powers on ECG
        Serial.printf("PROCESSING: Processing wake-up, acquiring and running sensors...\n");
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
        // Here, notify task manager that we're done (Event bit clear) 
        ecg_sleep();
        xQueueReset(ecgQueue_h); // Flush ECG queue
        digitalWrite(LED_BUILTIN, LOW);
        xEventGroupClearBits(sysEvent_h, PROCESSING_BIT);
        
    }
}

void task_ble(void* param){
    EventBits_t xEventBits;
    struct ble_packet incoming_ble_packet;
    bool ble_notify_status;
    for(;;){
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY); // Block here until awoken by processing or housekeeping task
        xEventGroupSetBits(sysEvent_h, BLE_BIT); // Let task_manager know we're running
        Serial.printf("BLE TASK: Task awake, advertising and bonding with device...\n");
        advertising->start(); // Start advertising
        while(1){
            xEventBits = xEventGroupGetBits(sysEvent_h);
            bool housekeep = ((xEventBits&HOUSEKEEPING_BIT) != 0) ? true : false;
            bool processing = ((xEventBits&PROCESSING_BIT) != 0) ? true : false;
            if(!housekeep && !processing && (uxQueueMessagesWaiting(bleQueue_h) == 0)){ // If neither task are running, then we don't need BLE anymore running
                // Also check that we didn't miss anything in the off-chance
                Serial.printf("BLE TASK: All processes requiring BLE done, breaking...\n");
                break;
            }
            if(xQueueReceive(bleQueue_h, &incoming_ble_packet, 500)){
                if(incoming_ble_packet.packet_type == BLE_ECG){
                    Serial.printf("BLE TASK: Sending HR: %d and HRV: %.2f over BLE\n", incoming_ble_packet.hr, incoming_ble_packet.hrv);
                    HrChar->setValue((uint8_t*)&incoming_ble_packet.hr, sizeof(incoming_ble_packet.hr));
                    ble_notify_status = HrChar->notify();
                    HrvChar->setValue((uint8_t*)&incoming_ble_packet.hrv, sizeof(incoming_ble_packet.hrv));
                    ble_notify_status &= HrvChar->notify();
                    if(!ble_notify_status){
                        Serial.printf("BLE TASK: Unable to notify\n");
                    } else {
                        Serial.printf("BLE TASK: Notified ECG feature successfully\n");
                    }
                } else { // House keeping packet
                    Serial.printf("BLE TASK: Sending battery level to mobile app\n");
                    BattChar->setValue((uint8_t*)&incoming_ble_packet.battery_level, sizeof(incoming_ble_packet.battery_level));
                    ble_notify_status = BattChar->notify();
                    if(!ble_notify_status){
                        Serial.printf("HOUSEKEEPING: BLE -> Unable to notify\n");
                    } else {
                        Serial.printf("HOUSEKEEPING: BLE -> Battery alert notified, disconnecting...\n");
                    }
                }
            }
        }
        
        // Stop advertising, close connection when processing task is done
        if(ble_connected) {
            Serial.printf("BLE TASK: Processing task complete, closing connection...\n");
            ble_server->disconnect(curr_conn_handle);
            ble_connected = false;
        }
        advertising->stop();
        xEventGroupClearBits(sysEvent_h, BLE_BIT);
    }
}

void task_data_transmit(void* param){
    uint8_t TICK = 100; // 100ms
    bool running = false;
    uint32_t ulNotifyValue;
    event req_event;
    for(;;){
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        Serial.printf("DATA TRANSMIT: Attempting data transmission...\n");
        // Can't stay connected to MQTT during light sleep, so try connection here
        mqtt_client.connect("SEAM-BP Device");
        vTaskDelay(pdMS_TO_TICKS(2000));
        if(!mqtt_client.connected()){
            Serial.printf("DATA TRANSMIT: MQTT Broker connection failed... rescheduling transmission\n");
            req_event.type = DATA_TRANSMIT;
            req_event.periodic = false;
            req_event.period_ms = 5000;
            xQueueSend(eventReq_h, &req_event, 0);
        } else {
            Serial.printf("DATA TRANSMIT: Transmitting data...\n");
            mqtt_client.disconnect(); // Force disconnect
        }
        xEventGroupClearBits(sysEvent_h, DATA_TRANSMIT_BIT); 
    }
}

void task_housekeeping(void* param){
    float battery_level;
    bool alert_battery;
    bool alerted_ble = false;
    static uint8_t ble_retry_count = 0;
    static uint8_t wifi_retry_count = 0;
    struct ble_packet ble_hk_packet;
    for(;;){
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY); // BLOCK - wait for task manager notification
        digitalWrite(LED_BUILTIN, HIGH);
        xTaskNotifyGive(bleTask_h); // Wake BLE task to start bond and receive data to transmit to mobile app
        
        xSemaphoreTake(i2c_lock, portMAX_DELAY); // BLOCK - wait for i2c bus to be available
        if(battery_monitor.isDeviceReady()){
            // If battery connected and ready, sample battery level
            battery_level = (battery_monitor.cellPercent() > 100) ? 100 : battery_monitor.cellPercent(); // rail at 100%
            Serial.printf("HOUSEKEEPING: Battery level: %f\n", battery_level);
            alert_battery = (battery_level < 20) ? true : false;
        } else {
            Serial.printf("HOUSEKEEPING: ERROR -> MAX17048 not connected\n");
        }
        xSemaphoreGive(i2c_lock);

        while(!ble_connected && ble_retry_count < 15){
            Serial.printf("HOUSEKEEPING: BLE connection not established, waiting a bit longer for bond...\n");
            vTaskDelay(pdMS_TO_TICKS(1000));
            ble_retry_count++;
        }

        if(ble_connected){ // Just send no matter what for now, for low battery only add && alert_battery
            ble_hk_packet.battery_level = battery_level;
            ble_hk_packet.packet_type = BLE_HK;
            xQueueSend(bleQueue_h, &ble_hk_packet, 0); // Send to BLE task to transmit
        } else {
            Serial.printf("HOUSEKEEPING: BATTERY ALERT FAIL -> BLE not connected\n");
        }

        while(WiFi.status() != WL_CONNECTED && wifi_retry_count < 5){
            Serial.printf("HOUSEKEEPING: WiFi connection not established, retrying...\n");
            WiFi.begin(ssid, password);
            vTaskDelay(pdMS_TO_TICKS(1000));
            wifi_retry_count++;
        }
        if(WiFi.status() == WL_CONNECTED){
            Serial.printf("HOUSEKEEPING: WiFi connected\n");
            time_sync(); // <- might need to restrict time on time_sync, might take too long in which case
                         // might wanna just reschedule for another time...
            WiFi.disconnect(true); // Disconnect WiFi
        }
        ble_retry_count = 0;
        wifi_retry_count = 0;
        digitalWrite(LED_BUILTIN, LOW);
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
            if(myECG.pt_samp_ready){
                myECG.pt_samp_ready = false;
                JsonArray data_arr = ecg_debug_json.createNestedArray("ECG");
                //Serial.printf("ECG Timestamp: %d\n",(float)myECG.nsamp_pt*(1/100));
                ecg_debug_json["ECG timestamp (ms)"] = (float)myECG.nsamp_pt*(float)(1/200.0f)*1000.0f;
                ecg_debug_json["ECG"] = myECG.pt_sample;
                String ecg_data;
                serializeJson(ecg_debug_json, ecg_data);
                mqtt_client.publish("seambp/uah/debug_ecg", ecg_data.c_str());
            }
        }   

        // Handle PPG
        myPPG.update();
        if(myPPG.ppg_debug_ready && mqtt_client.connected()){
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
    //advertising->start();
    Serial.printf("SETUP: BLE initialized\n");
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

void PPG_begin () {
    // Create MAX86174 object
    ppg_sensor = new MAX86174(5,18);
    ppg_sensor->ppg_configuration = ppg_config; // Assign class object to external var from main.cpp
    while(ppg_sensor->begin(Wire, I2C_SPEED_FAST) == false){
        Serial.println("PPG sensor not found.");
        delay(500);
    }
    ppg_sensor->setup();
    #if DEBUG == 1
    Serial.println("PPG module initialized.");
    #endif

}

void PPG_update() {
    // check samples
    // int wl = -1;
    auto numNewSamples = ppg_sensor->check();

    while (ppg_sensor->samples.empty() == false) {
    // read samples
    raw_sample = ppg_sensor->samples.front();
    ppg_sensor->samples.pop_front(); 

    float input = (float)(raw_sample.val);
    switch(raw_sample.tag){
            case MAX86174_TAG_MEAS1_PPG2: myPPG1.update(input);  break;  // 950nm on PD2 (PD2 on chip)
            case MAX86174_TAG_MEAS3_PPG2: myPPG2.update(input);  break;  // 810nm on PD2 (PD2 on chip)
            case MAX86174_TAG_MEAS4_PPG2: myPPG3.update(input);  break;  // 670 & 770nm shorted on PD2 (PD2 on chip)
        }
    }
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
	Serial.print("HOUSEKEEPING: Getting local time from server...");
	
	struct tm time_info;
	// 10 retries to get local time from server
	for(int i=0; i<10; i++){
		if(getLocalTime(&time_info)){
			Serial.print("SETUP: Synced!\n");
			return;
		} else {
			vTaskDelay(pdMS_TO_TICKS(200));
			Serial.print(".");
		}
	}
	Serial.printf("HOUSEKEEPING: ERROR -> Failed to sync time\n");
}

void ecg_wakeup(){
    xSemaphoreTake(i2c_lock, portMAX_DELAY); // BLOCK - wait for i2c bus to be available
    attachInterrupt(digitalPinToInterrupt(PIN_RDY), ecgRdyISR, FALLING); // Attach interrupt again
    myECG.ads1219.startSync(); // Wake up ADS1219 and start conversions
    Serial.printf("PROCESSING: Powering up ADS1219's conversions\n");
    xSemaphoreGive(i2c_lock);
}

void ecg_sleep(){
    xSemaphoreTake(i2c_lock, portMAX_DELAY); // BLOCK - wait for i2c bus to be available
    myECG.ads1219.powerDown();
    //detachInterrupt(digitalPinToInterrupt(PIN_RDY)); // Detach RDY interrupt
    Serial.printf("PROCESSING: Powering down ADS1219's conversions\n");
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







