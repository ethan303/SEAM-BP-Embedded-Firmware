#include <Arduino.h>
#include "WiFi.h"
#include "NimBLEDevice.h"
#include "time.h"
#include "../lib/ECG.h"
#include "../lib/PPG.h"
#include "FreeRTOS.h"
#include "PubSubClient.h"
#include "../lib/EventManager.h"
#include "../lib/definitions.h"
#include "Adafruit_MAX1704X.h"
//#include "../lib/ble_callbacks.h"
#include <esp_pm.h>
#include "mbedtls/aes.h" // <- BLE beacon encryption

const char* ntpServer = "pool.ntp.org";
TaskHandle_t procTask_h;
TaskHandle_t transmitTask_h;
TaskHandle_t debugTask_h;
TaskHandle_t ecgAcqTask_h;
TaskHandle_t ppgAcqTask_h;
TaskHandle_t managerTask_h;
TaskHandle_t housekeepTask_h;
TaskHandle_t bleTask_h;
TaskHandle_t bleShowcaseTask_h;
EventGroupHandle_t sysEvent_h;
QueueHandle_t eventReq_h;
QueueHandle_t ecgQueue_h;
QueueHandle_t bleQueue_h;
QueueHandle_t ppgFrameQueue_h;
SemaphoreHandle_t i2c_lock;

JsonDocument ppg_debug_json;
JsonDocument ecg_debug_json;
JsonDocument ecg_feature_json;
JsonDocument ppg_feature_json;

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
ppg_sample raw_sample;
bool meas1_ready = false;
bool meas2_ready = false;
bool meas3_ready = false;
bool ppg_debug_ready = false;
PPG ppg_950("950nm");
PPG ppg_810("810nm");
PPG ppg_670("670nm");
uint64_t nsamp_ppg = 0;

const char* aes_key = "seambp_67_key23b";
mbedtls_aes_context aes;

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

ECG myECG;

uint32_t last_wake_time = 0;

// BLE Definitions (ble_packet_type, ble_packet in definitions.h)
extern bool ble_connected;
NimBLEAdvertising* advertising = nullptr;

// Event Manager
EventManager Manager; // Scheduler class object for maintaining low power and RTOS tasks
struct event {
    eventType type;
    uint64_t scheduled_time_ms; // Time in milliseconds when the event is scheduled
    const char* description;
    void (EventManager::*callback)(); // Function to call when the event is handled
    bool periodic;
    uint32_t period_ms;
};

struct ppg_frame {
    int32_t wl_950_val;
    int32_t wl_810_val;
    int32_t wl_670_val;
    uint32_t timestamp; // In numsamp
};

Adafruit_MAX17048 battery_monitor;

void sendSerial(int32_t wl1, int32_t wl2, int32_t wl3, int32_t ecg);

void gpio_init();
void sensor_init();

// Connections
void ble_init();
void conn_maintain();
void time_sync();

// ECG & ADS1219 power management
void ecg_wakeup();
void ecg_sleep();

// PPG
void ppg_begin();
void ppg_update();

// Interrupt handlers
void IRAM_ATTR ecgRdyISR();
float current_battery();
void IRAM_ATTR ecgWakeISR();
void IRAM_ATTR ppgRdyISR();

float current_battery();


/*------- RTOS Tasks -------*/ 
void task_manager(void*);       // Manages wakeups for events
// -> Event tasks
void task_process(void*);
void task_data_transmit(void*);
void task_housekeeping(void*);  // Polls battery
void task_ble(void*);

// -> High priority acquisition tasks
void task_ecg_acquire(void*);       // Awoken by interrupt attached to RDY pin on ADS1219
void task_ppg_acquire(void*);

// -> Debug task
void task_debug(void*);         // Runs MQTT connection, acquisition and filtering of PPG & ECG signals for debug interface
void task_ble_showcase(void*);  // Low-priority BLE advertising for showcase (battery + optional HR/HRV from queue)
/*------- --------- -------*/ 


void setup(){
	
	Serial.begin(460800);
	delay(1000);
    
    mqtt_client.setServer(broker_id, broker_port);
    ble_init();
    gpio_init();
    configTime((-5*3600), 0, ntpServer);
    gettimeofday(&(Manager.time), NULL);


    #if SLEEP
        esp_pm_configure(&pm_config); // Enable automatic light sleep
    #endif
    
    sensor_init(); // Initialize ECG, PPG, and Battery monitor hardware & I2C bus
	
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
    ppgFrameQueue_h = xQueueCreate(20, sizeof(ppg_frame));
    i2c_lock = xSemaphoreCreateMutex();
    xTaskCreate(task_ecg_acquire, "ECGAcqTask", 4096, NULL, 19, &ecgAcqTask_h);
    xTaskCreate(task_ppg_acquire, "PPGAcqTask", 4096, NULL, 18, &ppgAcqTask_h);

    // Encryption init
    mbedtls_aes_init(&aes);
    mbedtls_aes_setkey_enc(&aes, (const unsigned char*)aes_key, 128);


    #if DEBUG
        // Make sure connected to MQTT and WiFi for running debug setup
        // Runs a single debug task for handling everything
        advertising->start();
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
        xTaskCreatePinnedToCore(task_ble_showcase, "BLEShowcase", 4096, NULL, 5, &bleShowcaseTask_h, 1); // Low priority (5) for showcase
        attachInterrupt(digitalPinToInterrupt(PIN_RDY), ecgRdyISR, FALLING); // Active low (attach interrupt after creating task)
        attachInterrupt(digitalPinToInterrupt(A2), ppgRdyISR, FALLING);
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
    uint32_t TICKLESS_THRESHOLD_MS = 2000; // Threshold for when kernel puts device in light sleep?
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
        myECG.rpeak_state = WAKE;
        ecg_sleep();
        xQueueReset(ecgQueue_h); // Flush ECG queue
        digitalWrite(LED_BUILTIN, LOW);
        xEventGroupClearBits(sysEvent_h, PROCESSING_BIT);
    }
}

void task_ble(void* param){
    EventBits_t xEventBits;
    struct ble_packet incoming_ble_packet;
    // Fixed 3-byte manufacturing data for beacon. Mobile app reads all 3 every scan.
    // Filled asynchronously: BLE_ECG updates [0],[1]; BLE_HK updates [2].
    uint8_t data_to_send[BLE_MFG_DATA_LEN] = {0,0,0};
    uint8_t in_block[16] = {0};
    uint8_t out_block[16] = {0};
    uint8_t encrpyted_ble_data[BLE_MFG_DATA_LEN] = {0,0,0};
    for(;;){
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY); // Block here until awoken by processing or housekeeping task
        xEventGroupSetBits(sysEvent_h, BLE_BIT); // Let task_manager know we're running
        Serial.printf("BLE TASK: Task awake, advertising and receiving data packets...\n");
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
                if(incoming_ble_packet.packet_type == BLE_ECG){ // HR and HRV (bytes 0, 1)
                    Serial.printf("BLE TASK: Receiving ECG BLE packet...\n");
                    int hr = (int)(incoming_ble_packet.hr);
                    data_to_send[0] = (uint8_t)((hr < 0) ? 0 : (hr > 255) ? 255 : hr);
                    int hrv = (int)(incoming_ble_packet.hrv);
                    data_to_send[1] = (uint8_t)((hrv < 0) ? 0 : (hrv > 255) ? 255 : hrv); // restrict to 0-255
                } else { // BLE_HK: battery (byte 2)
                    Serial.printf("BLE TASK: Receiving battery level BLE packet...\n");
                    
                    int bl = (int)(incoming_ble_packet.battery_level);
                    data_to_send[2] = (uint8_t)((bl < 0) ? 0 : (bl > 100) ? 100 : bl); // restrict to 0-100
                }
                Serial.printf("BLE TASK: packet [HR=%u HRV=%u Bat=%u]\n", data_to_send[0], data_to_send[1], data_to_send[2]);
                memcpy(in_block, data_to_send, 3);
                mbedtls_aes_crypt_ecb(&aes, MBEDTLS_AES_ENCRYPT, in_block, out_block);
                memcpy(encrpyted_ble_data, out_block, 3);
                advertising->setManufacturerData(encrpyted_ble_data, BLE_MFG_DATA_LEN);
                //Serial.printf("BLE TASK: Broadcasting encrypted BLE data: [HR:%u HRV=%u Bat=%u]\n", encrpyted_ble_data[0], encrpyted_ble_data[1], encrpyted_ble_data[2]);
                // TAKE FIRST 3 BYTES
            }
            // TODO: also encrypt data before sending for final production
        }
        
        // Stop advertising, close connection when processing task is done
        Serial.printf("BLE TASK: Processing task complete, stopping advertising...\n");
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
            //transmit_data(); // Checks buffers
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


        ble_hk_packet.battery_level = battery_level;
        ble_hk_packet.packet_type = BLE_HK;
        xQueueSend(bleQueue_h, &ble_hk_packet, 0); // Send to BLE task to transmit
        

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

void task_ble_showcase(void* param){
    struct ble_packet incoming_ble_packet;
    uint8_t data_to_send[BLE_MFG_DATA_LEN] = {0, 0, 0};
    uint8_t in_block[16] = {0};
    uint8_t out_block[16] = {0};
    uint8_t encrypted_ble_data[BLE_MFG_DATA_LEN] = {0, 0, 0};
    const uint32_t BATTERY_UPDATE_MS = 5000;
    uint32_t last_battery_update = 0;

    advertising->start();
    Serial.printf("BLE SHOWCASE: Advertising started, low-priority queue receive\n");

    for(;;){
        if(xQueueReceive(bleQueue_h, &incoming_ble_packet, pdMS_TO_TICKS(500))){
            if(incoming_ble_packet.packet_type == BLE_ECG){
                int hr = (int)(incoming_ble_packet.hr);
                data_to_send[0] = (uint8_t)((hr < 0) ? 0 : (hr > 255) ? 255 : hr);
                int hrv = (int)(incoming_ble_packet.hrv);
                data_to_send[1] = (uint8_t)((hrv < 0) ? 0 : (hrv > 255) ? 255 : hrv);
            } else {
                int bl = (int)(incoming_ble_packet.battery_level);
                data_to_send[2] = (uint8_t)((bl < 0) ? 0 : (bl > 100) ? 100 : bl);
            }
            memcpy(in_block, data_to_send, 3);
            mbedtls_aes_crypt_ecb(&aes, MBEDTLS_AES_ENCRYPT, in_block, out_block);
            memcpy(encrypted_ble_data, out_block, 3);
            advertising->setManufacturerData(encrypted_ble_data, BLE_MFG_DATA_LEN);
        }

        uint32_t now = millis();
        if((now - last_battery_update) >= BATTERY_UPDATE_MS){
            last_battery_update = now;
            float bat = current_battery();
            int bl = (int)bat;
            data_to_send[2] = (uint8_t)((bl < 0) ? 0 : (bl > 100) ? 100 : bl);
            memcpy(in_block, data_to_send, 3);
            mbedtls_aes_crypt_ecb(&aes, MBEDTLS_AES_ENCRYPT, in_block, out_block);
            memcpy(encrypted_ble_data, out_block, 3);
            advertising->setManufacturerData(encrypted_ble_data, BLE_MFG_DATA_LEN);
        }

        vTaskDelay(pdMS_TO_TICKS(50));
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

void task_ppg_acquire(void* param){
    uint16_t num_samples;
    uint32_t curr_time = 0;
    struct ppg_frame curr_frame;
    static bool skip_first; // MAX86174A produces start at first, so ignore that
    bool ready_950 = false;
    bool ready_810 = false;
    bool ready_670 = false;
    for(;;){
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY); // Block here
        xSemaphoreTake(i2c_lock, portMAX_DELAY);
        num_samples = ppg_sensor->check(); // <- should be 3 here
        xSemaphoreGive(i2c_lock);
        // if num_samples != 3, then dropped, skip?
        // Serial.printf("num samples: %d\n", num_samples);
        // Serial.printf("PPG driver fifo size: %d\n", ppg_sensor->samples.size());
        
        while(!ppg_sensor->samples.empty()){
            // Form PPG frame struct
            raw_sample = ppg_sensor->samples.front();
            ppg_sensor->samples.pop_front();
            switch(raw_sample.tag){
                case MAX86174_TAG_MEAS1_PPG2: 
                    curr_frame.wl_950_val = raw_sample.val; 
                    ready_950 = true;
                break;
                case MAX86174_TAG_MEAS2_PPG2: 
                    curr_frame.wl_810_val = raw_sample.val;
                    ready_810 = true;
                break;
                case MAX86174_TAG_MEAS3_PPG2: 
                    curr_frame.wl_670_val = raw_sample.val;
                    ready_670 = true;
                break;
            }

            if(ready_950 && ready_810 && ready_670){
                ready_950 = false;
                ready_810 = false;
                ready_670 = false;
                nsamp_ppg++;
                curr_frame.timestamp = nsamp_ppg;
                xQueueSend(ppgFrameQueue_h, &curr_frame, 0);
                //Serial.printf("nsamp_ppg: %d\n", nsamp_ppg);
            }
        }
        

        curr_time = millis();
        //Serial.printf("Number of samples in MAX86174: %d\n", num_samples);
        
    }
}

void IRAM_ATTR ppgRdyISR(){
    // Triggered by the INTB pin on the MAX86174A
    // Wakes up high priority task when frame is complete
    // May need to keep in mind that timing isn't perfect
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    vTaskNotifyGiveFromISR(ppgAcqTask_h, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}


void task_debug(void* param){
    // Task that is only awoken to assemble JSON and send over MQTT
    uint64_t start_time;
    int32_t ecg_sample;
    struct ppg_frame ppg_in_frame;
    uint16_t k = 0;
    bool lop, lon;
    bool asleep;
    static uint32_t last_ppg_rate_check_ms = 0;
    static uint32_t last_ppg_numSamp = 0;
    for(;;){
        start_time = millis();
        conn_maintain();
        if(mqtt_connected){
            mqtt_client.loop();
        }
        
        // Handle ECG
        lop = digitalRead(PIN_LOP);
        lon = digitalRead(PIN_LON);
        while(xQueueReceive(ecgQueue_h, &ecg_sample, 0)){ // Process ECG sample by sample
            if(!lon && !lop){
                myECG.update(ecg_sample);
                if(myECG.ds_samp_ready){
                    //Serial.printf("GETTING DS_SAMP NOW\n");
                    myECG.ds_samp_ready = false;
                    ecg_debug_json["ECG timestamp (ms)"] = (float)myECG.nsamp_ds*(float)(1/200.0f)*1000.0f;
                    ecg_debug_json["ECG"] = (myECG.rpeak_state == UNSTABLE || myECG.rpeak_state == WAKE) ? 0 : myECG.ds_sample;
                    String ecg_data;
                    serializeJson(ecg_debug_json, ecg_data);
                    mqtt_client.publish("seambp/uah/debug_ecg", ecg_data.c_str());
                    if(myECG.ecg_features_ready){
                        Serial.printf("Assembling feature json and sending over MQTT...\n");
                        myECG.ecg_features_ready = false;
                        String ecg_features;
                        ecg_feature_json["rr_interval_ms"] = myECG.ECG_Features.rr_interval_ms;
                        ecg_feature_json["r_peak_amplitude"] = myECG.ECG_Features.r_peak_amplitude;
                        ecg_feature_json["baseline_amplitude"] = myECG.ECG_Features.baseline_amplitude;
                        ecg_feature_json["heart_rate"] = myECG.ECG_Features.heart_rate;
                        ecg_feature_json["hrv_ms"] = myECG.ECG_Features.hrv_ms;
                        serializeJson(ecg_feature_json, ecg_features);
                        mqtt_client.publish("seambp/uah/ecg_features", ecg_features.c_str());
                    }
                }
            }
        }

        // Handle PPG
        while(xQueueReceive(ppgFrameQueue_h, &ppg_in_frame, 0)){
           // Assemble JSON and send
           // Current values in timeslot 0 for LPF output should be it
            ppg_950.update((float)ppg_in_frame.wl_950_val);
            ppg_810.update((float)ppg_in_frame.wl_810_val);
            ppg_670.update((float)ppg_in_frame.wl_670_val);

            ppg_debug_json["PPG timestamp (ms)"] = (float)nsamp_ppg*(1/100.0f)*1000.0f;
            ppg_debug_json["950nm"] = ppg_950.filteredSample[0];
            ppg_debug_json["810nm"] = ppg_810.filteredSample[0];
            ppg_debug_json["670nm"] = ppg_670.filteredSample[0];
            String d_data;
            serializeJson(ppg_debug_json, d_data);
            //Serial.printf("Sending PPG Frame to MQTT\n");
            mqtt_client.publish("seambp/uah/debug_ppg", d_data.c_str());
        }

        // Handle PPG features - per wavelength when features are ready (heartbeat completed)
        if (ppg_950.features_ready || ppg_810.features_ready || ppg_670.features_ready) {
            if (mqtt_client.connected()) {
                ppg_feature_json.clear();

                if (ppg_950.features_ready) {
                    ppg_950.features_ready = false;
                    ppg_feature_json["wavelength"] = "950nm";
                    ppg_feature_json["950nm_ppg_hr"] = ppg_950.currentFeatures.ppg_hr;
                    ppg_feature_json["950nm_ppg_rr_int"] = (uint32_t)ppg_950.currentFeatures.ppg_rr_int;
                    ppg_feature_json["950nm_pulse_st"] = (uint32_t)ppg_950.currentFeatures.pulse_st;
                    ppg_feature_json["950nm_pulse_midt"] = (uint32_t)ppg_950.currentFeatures.pulse_midt;
                    ppg_feature_json["950nm_pulse_endt"] = (uint32_t)ppg_950.currentFeatures.pulse_endt;
                    ppg_feature_json["950nm_pulse_height"] = (uint32_t)ppg_950.currentFeatures.pulse_height;
                    ppg_feature_json["950nm_pulse_width"] = (uint32_t)ppg_950.currentFeatures.pulse_width;
                }
                if (ppg_810.features_ready) {
                    ppg_810.features_ready = false;
                    ppg_feature_json["wavelength"] = "810nm";
                    ppg_feature_json["810nm_ppg_hr"] = ppg_810.currentFeatures.ppg_hr;
                    ppg_feature_json["810nm_ppg_rr_int"] = (uint32_t)ppg_810.currentFeatures.ppg_rr_int;
                    ppg_feature_json["810nm_pulse_st"] = (uint32_t)ppg_810.currentFeatures.pulse_st;
                    ppg_feature_json["810nm_pulse_midt"] = (uint32_t)ppg_810.currentFeatures.pulse_midt;
                    ppg_feature_json["810nm_pulse_endt"] = (uint32_t)ppg_810.currentFeatures.pulse_endt;
                    ppg_feature_json["810nm_pulse_height"] = (uint32_t)ppg_810.currentFeatures.pulse_height;
                    ppg_feature_json["810nm_pulse_width"] = (uint32_t)ppg_810.currentFeatures.pulse_width;
                }
                if (ppg_670.features_ready) {
                    ppg_670.features_ready = false;
                    ppg_feature_json["wavelength"] = "670nm";
                    ppg_feature_json["670nm_ppg_hr"] = ppg_670.currentFeatures.ppg_hr;
                    ppg_feature_json["670nm_ppg_rr_int"] = (uint32_t)ppg_670.currentFeatures.ppg_rr_int;
                    ppg_feature_json["670nm_pulse_st"] = (uint32_t)ppg_670.currentFeatures.pulse_st;
                    ppg_feature_json["670nm_pulse_midt"] = (uint32_t)ppg_670.currentFeatures.pulse_midt;
                    ppg_feature_json["670nm_pulse_endt"] = (uint32_t)ppg_670.currentFeatures.pulse_endt;
                    ppg_feature_json["670nm_pulse_height"] = (uint32_t)ppg_670.currentFeatures.pulse_height;
                    ppg_feature_json["670nm_pulse_width"] = (uint32_t)ppg_670.currentFeatures.pulse_width;
                }

                String ppg_features;
                serializeJson(ppg_feature_json, ppg_features);
                mqtt_client.publish("seambp/uah/ppg_features", ppg_features.c_str());
            }
        }
        
        //Serial.printf("Total time for task: %d\n", millis() - start_time);
        vTaskDelay(pdMS_TO_TICKS(10));

    }
}

float current_battery(){
    float batt = 0.0f;
    xSemaphoreTake(i2c_lock, portMAX_DELAY);
    if(battery_monitor.isDeviceReady()){
        batt = (battery_monitor.cellPercent() > 100) ? 100.0f : battery_monitor.cellPercent();
    }
    xSemaphoreGive(i2c_lock);
    return batt;
}

void sensor_init(){
    Wire.begin(SDA, SCL, I2C_SPEED_FAST); // Use fast I2C speed for fast sampling
    ppg_begin();
	myECG.begin();
    if(!battery_monitor.begin()){
        // Error, battery not connected
        Serial.printf("SETUP: Battery not connected!\n");
    } else {
        Serial.printf("SETUP: Battery monitor online!\n");
    }
    Wire.setClock(I2C_SPEED_FAST); // Reset the speed if sensor drivers overrode them
}


void ble_init(){
    Serial.printf("SETUP: Initializing BLE core...\n");
    NimBLEDevice::init("SEAM-BP Device");

    // Only set up advertising since we are using a beacon
    advertising = NimBLEDevice::getAdvertising();
    advertising->setName("SEAM-BP Device");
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
    pinMode(A2, INPUT_PULLUP); // A2 (16) INTB pin, used for frame ready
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

void ppg_begin() {
    // Create MAX86174 object
    ppg_sensor = new MAX86174(5,18);
    if(ppg_sensor->begin(Wire, I2C_SPEED_FAST) == false){
        Serial.println("PPG sensor not found.");
        delay(500);
    }
    ppg_sensor->setup();
    #if DEBUG == 1
    Serial.println("PPG module initialized.");
    #endif

}

void ppg_update() {
    // check samples
    xSemaphoreTake(i2c_lock, portMAX_DELAY); // BLOCK - wait for i2c bus to be available
    auto numNewSamples = ppg_sensor->check();
    xSemaphoreGive(i2c_lock);
    while (ppg_sensor->samples.empty() == false) {
        // read samples
        raw_sample = ppg_sensor->samples.front();
        ppg_sensor->samples.pop_front(); 
        float input = (float)(raw_sample.val);
        switch(raw_sample.tag){
            case MAX86174_TAG_MEAS1_PPG2: ppg_950.update(input); meas1_ready = true; break;  // 950nm on PD2 (PD2 on chip)
            case MAX86174_TAG_MEAS2_PPG2: ppg_810.update(input); meas2_ready = true; break;  // 810nm on PD2 (PD2 on chip)
            case MAX86174_TAG_MEAS3_PPG2: ppg_670.update(input); meas3_ready = true; break;  // 670nm on PD2 (PD2 on chip)
        }
        if(meas1_ready && meas2_ready && meas3_ready){ // <- this only works if they are filled in order (they typically are)
            //Serial.printf("ALL MEASUREMENT READY, SENDING TO DEBUG\n");
            ppg_debug_ready = true;
            meas1_ready = false;
            meas2_ready = false;
            meas3_ready = false;
            nsamp_ppg++;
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

// void sendSerial(int32_t wl1, int32_t wl2, int32_t wl3, int32_t ecg){
//   msg[0] = 0x55; // Header


//   msg[1] = (uint8_t)(wl1 & 0xFF);
//   msg[2] = (uint8_t)((wl1 >> 8) & 0xFF);
//   msg[3] = (uint8_t)((wl1 >> 16) & 0xFF);
//   msg[4] = (uint8_t)((wl1 >> 24) & 0xFF);

//   msg[5] = (uint8_t)((wl2 & 0xFF));
//   msg[6] = (uint8_t)((wl2 >> 8) & 0xFF);
//   msg[7] = (uint8_t)((wl2 >> 16) & 0xFF);
//   msg[8] = (uint8_t)((wl2 >> 24) & 0xFF);

//   msg[9] = (uint8_t)((wl3 & 0xFF));
//   msg[10] = (uint8_t)((wl3 >> 8) & 0xFF);
//   msg[11] = (uint8_t)((wl3 >> 16) & 0xFF);
//   msg[12] = (uint8_t)((wl3 >> 24) & 0xFF);

//   msg[13] = (uint8_t)((ecg & 0xFF));
//   msg[14] = (uint8_t)((ecg >> 8) & 0xFF);
//   msg[15] = (uint8_t)((ecg >> 16) & 0xFF);
//   msg[16] = (uint8_t)((ecg >> 24) & 0xFF);


//   msg[SERIAL_LENGTH-1] = msg[1];
//   for(int i=2; i<SERIAL_LENGTH-1; i++){
//     msg[SERIAL_LENGTH-1] = (byte) (msg[SERIAL_LENGTH-1] + msg[i]);
//   }
//   Serial.write(msg, SERIAL_LENGTH);
// }

void loop() { /* NOTHING HERE, RTOS SCHEDULER HANDLES */}







