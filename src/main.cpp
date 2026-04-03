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
#include "../lib/seambp.pb.h"
#include "pb_encode.h"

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
EventGroupHandle_t wifiEvent_h;
QueueHandle_t eventReq_h;
QueueHandle_t ecgQueue_h;
QueueHandle_t bleQueue_h;
QueueHandle_t ppgFrameQueue_h;
QueueHandle_t ReadyFeaturePacketQ_h;
QueueHandle_t ReadyWaveformPacketQ_h;
QueueHandle_t FreeFeaturePacketQ_h;
QueueHandle_t FreeWaveformPacketQ_h;
SemaphoreHandle_t i2c_lock;

JsonDocument ppg_debug_json;
JsonDocument ecg_debug_json;

enum packet_t {WF, FEAT};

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

SeamFeaturePacket feature_packets[100];
SeamWaveformPacket waveform_packets[20];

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
void wifi_event_handler(WiFiEvent_t);

void transmit_data(uint8_t, enum packet_t);

/*------- RTOS Tasks -------*/ 
void task_manager(void*);       // Manages wakeups for events
// -> Event tasks
void task_process(void*);
void task_data_transmit(void*);
void task_housekeeping(void*);  // Polls battery
void task_ble(void*);
void task_wifi(void*);

// -> High priority acquisition tasks
void task_ecg_acquire(void*);       // Awoken by interrupt attached to RDY pin on ADS1219
void task_ppg_acquire(void*);

// -> Debug task
void task_debug(void*);         // Runs MQTT connection, acquisition and filtering of PPG & ECG signals for debug interface
/*------- --------- -------*/ 


void setup(){
	
	Serial.begin(460800);
	delay(1000);
    
    WiFi.onEvent(wifi_event_handler); // Connect event handler
    mqtt_client.setServer(broker_id, broker_port);
    mqtt_client.setBufferSize(4096); // Try larger mqtt buffer size!
    setCpuFrequencyMhz(80);
    ble_init();
    gpio_init();
    configTime((-5*3600), 0, ntpServer);
    gettimeofday(&(Manager.time), NULL);


    #if SLEEP
        esp_pm_configure(&pm_config); // Enable automatic light sleep
    #endif
    
    sensor_init(); // Initialize ECG, PPG, Battery monitor hardware & I2C bus
	
	for(int i=0; i<20; i++){
		// Flash LED to signal full READY
		digitalWrite(LED_BUILTIN, HIGH);
		delay(40);
		digitalWrite(LED_BUILTIN, LOW);
		delay(40);
	}

    // No matter if it's a debug run , we need ECG acq interrupt & HP task
    // Before attaching interrupt, clear sensor state
    bleQueue_h = xQueueCreate(20, sizeof(ble_packet));
    eventReq_h = xQueueCreate(20, sizeof(event));
    ecgQueue_h = xQueueCreate(30, sizeof(int32_t));
    ppgFrameQueue_h = xQueueCreate(20, sizeof(ppg_frame));
    ReadyFeaturePacketQ_h = xQueueCreate(100, sizeof(uint8_t)); // Processing -> Transmit
    ReadyWaveformPacketQ_h = xQueueCreate(50, sizeof(uint8_t));
    FreeFeaturePacketQ_h = xQueueCreate(100, sizeof(uint8_t));  // Transmit -> Processing
    FreeWaveformPacketQ_h = xQueueCreate(50, sizeof(uint8_t));
    i2c_lock = xSemaphoreCreateMutex();
    xTaskCreate(task_ecg_acquire, "ECGAcqTask", 2048, NULL, 19, &ecgAcqTask_h);
    xTaskCreate(task_ppg_acquire, "PPGAcqTask", 2048, NULL, 18, &ppgAcqTask_h);

    for(int i = 0; i < 100; i++){ // Prime the free queue so the processing task can take from it
        feature_packets[i].has_ecg_feature_packet = true;
        feature_packets[i].has_ppg_feature_packet_950 = true;
        feature_packets[i].has_ppg_feature_packet_810 = true;
        feature_packets[i].has_ppg_feature_packet_670 = true;
        xQueueSend(FreeFeaturePacketQ_h, &i, 0);
    }
    for(int i = 0; i < 20; i++){
        xQueueSend(FreeWaveformPacketQ_h, &i, 0);
    }
    
    // Encryption init
    mbedtls_aes_init(&aes);
    mbedtls_aes_setkey_enc(&aes, (const unsigned char*)aes_key, 128);


    #if DEBUG
        // Make sure connected to MQTT and WiFi for running debug setup
        // Runs a single debug task for handling everything
        // advertising->start();
        // WiFi.begin(ssid, password);
        // // Serial.print("SETUP: Connecting to WiFi.");
        // while (WiFi.status() != WL_CONNECTED) {
        //     delay(500);
        //     // Serial.print(".");
        // }
        // // Serial.printf("\nSETUP: WiFi connected! IP address: %s\n", WiFi.localIP().toString().c_str());
        // mqtt_client.connect("SEAM-BP-DebugClient");
        // delay(2000);
        // if(mqtt_client.connected()){
        //     Serial.printf("SETUP: Connected to MQTT broker at %s\n", broker_id);
        // } else {
        //     Serial.printf("SETUP: Failed to connect to MQTT broker at %s\n", broker_id);
        // }
        Serial.println("SETUP: SEAM-BP DEBUG device online, initializing peripherals...");
        xTaskCreate(task_debug, "DebugTask", 4096, NULL, 15, &debugTask_h);
        //attachInterrupt(digitalPinToInterrupt(PIN_ECG_RDY), ecgRdyISR, FALLING); // Active low (attach interrupt after creating task)
        attachInterrupt(digitalPinToInterrupt(PIN_PPG_RDY), ppgRdyISR, FALLING);
        
    #else
        Serial.println("SETUP: SEAM-BP device online, initializing peripherals...");
        sysEvent_h = xEventGroupCreate();
        wifiEvent_h = xEventGroupCreate();
        xTaskCreatePinnedToCore(task_data_transmit, "DataTransmitTask", 10240, NULL, 15, &transmitTask_h, 0); // Pin to core 0
        xTaskCreatePinnedToCore(task_ble, "BLETask", 4096, NULL, 18, &bleTask_h, 0); // Pin to core 0
        xTaskCreatePinnedToCore(task_process, "ProcessingTask", 10240, NULL, 18, &procTask_h, 1);
        xTaskCreate(task_housekeeping, "HousekeepingTask", 4096, NULL, 7, &housekeepTask_h);
        xTaskCreate(task_manager, "ManagerTask", 4096, NULL, 6, &managerTask_h); // Init manager last
        attachInterrupt(digitalPinToInterrupt(PIN_LOP), ecgWakeISR, FALLING);
        attachInterrupt(digitalPinToInterrupt(PIN_LON), ecgWakeISR, FALLING);
        attachInterrupt(digitalPinToInterrupt(PIN_ECG_RDY), ecgRdyISR, FALLING); // Active low (attach interrupt after creating task)
        attachInterrupt(digitalPinToInterrupt(PIN_PPG_RDY), ppgRdyISR, FALLING);


        Manager.schedule_event(HOUSEKEEPING, 60000, true);
    #endif
	
  
}

void task_manager(void* param){
    int64_t time_next_event;
    EventBits_t xBits;
    uint32_t TICKLESS_THRESHOLD_MS = 2000; // Threshold for when kernel puts device in light sleep?
    event requested_event;
    for(;;){
        // Serial.printf("TASK MANAGER: Event wake up, Handling scheduled events...\n");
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
        // Serial.printf("TASK MANAGER: All tasks managed by task manager complete, checking time for next event...\n");
        
        time_next_event = Manager.get_time_until_next_event();
        if(time_next_event >= TICKLESS_THRESHOLD_MS){ // We have enough time before the next event to go to sleep
            Serial.printf("TASK MANAGER: Powering down sensors and going to \"sleep\"\n\n\n");
            WiFi.mode(WIFI_OFF);
            digitalWrite(LED_BUILTIN, LOW);
            #if SLEEP
                esp_sleep_enable_timer_wakeup(time_next_event*1000); // Convert to us
                esp_light_sleep_start();
            #endif
            WiFi.mode(WIFI_STA);
            vTaskDelay(pdMS_TO_TICKS(time_next_event));
        } else if(time_next_event <= TICKLESS_THRESHOLD_MS && time_next_event > 0){
            Serial.printf("TASK MANAGER: Not long enough to go asleep, so we'll just stay awake\n\n");
            digitalWrite(LED_BUILTIN, LOW);
            WiFi.mode(WIFI_OFF);
            #if SLEEP
                esp_sleep_enable_timer_wakeup(time_next_event*1000); // Convert to us
                esp_light_sleep_start();
            #endif
            WiFi.mode(WIFI_STA);
            vTaskDelay(pdMS_TO_TICKS(time_next_event));
        } else { 
            // Serial.printf("TASK MANAGER: Tasks overdue! Relooping task manager!\n");  
        } // Else, probably 0 or negative, which means we're behind and need to instantly loop and handle events
    }
}

void task_process(void* param){
    int32_t ecg_sample;
    ppg_frame ppg_sample;
    bool data_ready = false;
    uint64_t curr_ecg_peak_time = 0;
    bool have_ecg_peak = false;
    bool all_features_ready = false;
    uint16_t ptt_ms; // Only associated with PPG 950nm
    uint16_t pat_ms;
    uint16_t idx = 0;
    for(;;){
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);        // Notifed by wake ISR, not the task_manager

        // Debounce to see if this was an actual touch
        vTaskDelay(pdMS_TO_TICKS(250));
        if(digitalRead(PIN_LOP) || digitalRead(PIN_LON)){ continue; }// Kill this iteration if either are high (not touching)
        xEventGroupSetBits(sysEvent_h, PROCESSING_BIT); // Let task_manager know we're running and to wait on us
        xEventGroupSetBits(wifiEvent_h, WIFI_DATA_TRANSMISSION_BIT);
        xTaskNotifyGive(bleTask_h);
        xTaskNotifyGive(transmitTask_h);
        ecg_wakeup(); // Powers on ECG
        ppg_950.procState = PPG::INIT_PPG;
        ppg_810.procState = PPG::INIT_PPG;
        ppg_670.procState = PPG::INIT_PPG;
        have_ecg_peak = false;

        Serial.printf("PROCESSING: Processing wake-up, acquiring and running sensors...\n");
        while(1){ // Inner forever loop, ends if ECG LOD is detected or PPG PROX back to normal mode (poll those registers)

            while(xQueueReceive(ecgQueue_h, &ecg_sample, 0)){ // Process ECG sample by sample
                myECG.update(ecg_sample);
                if (myECG.ecg_features_ready) {
                    myECG.ecg_features_ready = false;
                    curr_ecg_peak_time = myECG.curr_abs_peak_time;
                    have_ecg_peak = true;
                    Serial.printf("have_ecg_peak set true.\n");
                }
            }

            while(xQueueReceive(ppgFrameQueue_h, &ppg_sample, 0)){
                ppg_670.update(ppg_sample.wl_670_val);
                ppg_810.update(ppg_sample.wl_810_val);
                ppg_950.update(ppg_sample.wl_950_val);
                all_features_ready = (ppg_670.features_ready && ppg_810.features_ready && ppg_950.features_ready);
                // Serial.printf("All features ready? %s\n", (all_features_ready) ? "Yes" : "No");
                int64_t dt = (int64_t)ppg_950.pulse_midt - (int64_t)curr_ecg_peak_time;
                // Serial.printf("Current dt: %d\n", dt);
                // if(all_features_ready && have_ecg_peak){
                //     Serial.printf("PROCESSING: Invalid PTT, clearing and continuing\n");
                //     have_ecg_peak = false;
                //     ppg_950.features_ready = false;
                //     ppg_810.features_ready = false;
                //     ppg_670.features_ready = false;
                // }
                
                if (all_features_ready && have_ecg_peak && (dt < 700) && (dt >= 0)) {
                    // All PPG features ready and ECG peak available; PTT window for this heartbeat
                    Serial.printf("PROCESSING: All features ready, assembling packet and sending...\n");
                  //  Serial.printf("previous pulse midt: %llu,\n current ecg peak time: %llu\n, current pulse midt: %llu\n", ppg_950.prev_pulse_midt, curr_ecg_peak_time, ppg_950.pulse_midt);
                    ppg_950.currentFeatures.ptt = ppg_950.pulse_midt - curr_ecg_peak_time - 140;
                    ppg_950.currentFeatures.pat = ppg_950.pulse_st - curr_ecg_peak_time - 140;
                    ppg_810.currentFeatures.ptt = ppg_810.pulse_midt - curr_ecg_peak_time - 140;
                    ppg_810.currentFeatures.pat = ppg_810.pulse_st - curr_ecg_peak_time - 140;
                    ppg_670.currentFeatures.ptt = ppg_670.pulse_midt - curr_ecg_peak_time - 140;
                    ppg_670.currentFeatures.pat = ppg_670.pulse_st - curr_ecg_peak_time - 140;
                    Serial.printf("PROCESSING: PPG DN_TIME 950 -> %d\n", ppg_950.currentFeatures.dn_time);
                    if(xQueueReceive(FreeFeaturePacketQ_h, &idx, 0)){
                        // Get an index from the pool of free ones if available
                        memcpy(&feature_packets[idx].ecg_feature_packet, &myECG.ECG_Features, sizeof(myECG.ECG_Features));
                        memcpy(&feature_packets[idx].ppg_feature_packet_950, &ppg_950.currentFeatures, sizeof(ppg_950.currentFeatures));
                        memcpy(&feature_packets[idx].ppg_feature_packet_810, &ppg_810.currentFeatures, sizeof(ppg_810.currentFeatures));
                        memcpy(&feature_packets[idx].ppg_feature_packet_670, &ppg_670.currentFeatures, sizeof(ppg_670.currentFeatures));
                        feature_packets[idx].timestamp_ms = ppg_950.pulse_st - 140;
                        xQueueSend(ReadyFeaturePacketQ_h, &idx, 0); // Send index to transmit data task to signal ready
                        have_ecg_peak = false;
                        ppg_950.features_ready = false;
                        ppg_810.features_ready = false;
                        ppg_670.features_ready = false;
                    } else {
                        Serial.printf("PROCESSING: FreeFeaturePacket pool full, keeping fusion flags for retry\n");
                        // TODO: Implement popping an index from ReadyFeaturePacketQueue_h for circular implementation
                    }
                }
            }
            if(myECG.wf_ready && myECG.rpeak_state == SEARCH_PEAK){ // PPG should be ready here as well. We could have some leftover samples but should be handled by next call
                //Serial.printf("PROCESSING: Sending waveform packet index to transmit task...\n");
                myECG.wf_ready = false;
                if(xQueueReceive(FreeWaveformPacketQ_h, &idx, 0)){
                    memcpy(&waveform_packets[idx].ecg_transmit_buffer, &myECG.rp_x, sizeof(myECG.rp_x));
                    memcpy(&waveform_packets[idx].ppg_transmit_buffer_950, &ppg_950.transmit_buffer, sizeof(ppg_950.transmit_buffer));
                    memcpy(&waveform_packets[idx].ppg_transmit_buffer_810, &ppg_810.transmit_buffer, sizeof(ppg_810.transmit_buffer));
                    memcpy(&waveform_packets[idx].ppg_transmit_buffer_670, &ppg_670.transmit_buffer, sizeof(ppg_670.transmit_buffer));
                    waveform_packets[idx].timestamp_ms = millis() - 1000; // Starts 1s ago
                    xQueueSend(ReadyWaveformPacketQ_h, &idx, 0); // Send to ready to send queue
                } else {
                    // Empty, so no free waveform packets left in memory, probably offline and overflowed
                    // TODO: Implement popping an index for circular implementation
                }
            }
            
            vTaskDelay(pdMS_TO_TICKS(10)); // Wait 10ms before next batch

            if(digitalRead(PIN_LOP) || digitalRead(PIN_LON)){
                // If one high, user stopped touching, debounce and check again
                vTaskDelay(pdMS_TO_TICKS(250));
                if(digitalRead(PIN_LOP) || digitalRead(PIN_LON)){
                    break;
                }
            }
        }
        // Here, notify task manager that we're done (Event bit clear)
        ecg_sleep();
        xQueueReset(ecgQueue_h);        // Flush Queues
        xQueueReset(ppgFrameQueue_h);
        digitalWrite(LED_BUILTIN, LOW);
        xEventGroupClearBits(sysEvent_h, PROCESSING_BIT); // set xEventBit to 0 (signal to task_manager that we're done)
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
        // Serial.printf("BLE TASK: Task awake, advertising and receiving data packets...\n");
        NimBLEDevice::init("SEAM-BP Sensor");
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
                    // Serial.printf("BLE TASK: Receiving ECG BLE packet...\n");
                    int hr = (int)(incoming_ble_packet.hr);
                    data_to_send[0] = (uint8_t)((hr < 0) ? 0 : (hr > 255) ? 255 : hr);
                    int hrv = (int)(incoming_ble_packet.hrv);
                    data_to_send[1] = (uint8_t)((hrv < 0) ? 0 : (hrv > 255) ? 255 : hrv); // restrict to 0-255
                } else { // BLE_HK: battery (byte 2)
                    //Serial.printf("BLE TASK: Receiving battery level BLE packet...\n");
                    int bl = (int)(incoming_ble_packet.battery_level);
                    data_to_send[2] = (uint8_t)((bl < 0) ? 0 : (bl > 100) ? 100 : bl); // restrict to 0-100
                }
                //Serial.printf("BLE TASK: packet [HR=%u HRV=%u Bat=%u]\n", data_to_send[0], data_to_send[1], data_to_send[2]);
                memcpy(in_block, data_to_send, 3);
                mbedtls_aes_crypt_ecb(&aes, MBEDTLS_AES_ENCRYPT, in_block, out_block);
                memcpy(encrpyted_ble_data, out_block, 3);
                advertising->setManufacturerData(encrpyted_ble_data, BLE_MFG_DATA_LEN);
                //Serial.printf("BLE TASK: Broadcasting encrypted BLE data: [HR:%u HRV=%u Bat=%u]\n", encrpyted_ble_data[0], encrpyted_ble_data[1], encrpyted_ble_data[2]);
                // TAKE FIRST 3 BYTES
            }
        }
        
        // Stop advertising, close connection when processing task is done
        Serial.printf("BLE TASK: Processing task complete, stopping advertising...\n");
        advertising->stop();
        NimBLEDevice::deinit(false);
        xEventGroupClearBits(sysEvent_h, BLE_BIT);
    }
}

void task_data_transmit(void* param){
    uint8_t TICK = 100; // 100ms
    bool running = false;
    uint32_t ulNotifyValue;
    event req_event;
    EventBits_t xBits;
    uint8_t pidx;
    packet_t packet_type;
    for(;;){
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        xEventGroupSetBits(sysEvent_h, DATA_TRANSMIT_BIT);
        WiFi.begin(ssid, password); // Start the WiFi connection process, callback will set this via notification
        // Wait for up to 10s for connection!
        if(ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10000)) != 0){ // If we were notified...
            if((xEventGroupGetBits(wifiEvent_h) & WIFI_TIME_SYNC_BIT) == 1){
                time_sync();
                xEventGroupClearBits(wifiEvent_h, WIFI_TIME_SYNC_BIT);
            }
            
            if((xEventGroupGetBits(wifiEvent_h) & WIFI_DATA_TRANSMISSION_BIT) == 0x02){
                // Else, we need to transmit data
                String clientId = "SEAM-BP-" + String(random(0xffff), HEX);
                mqtt_client.connect(clientId.c_str());
                vTaskDelay(pdMS_TO_TICKS(2000));
                while(uxQueueMessagesWaiting(ReadyFeaturePacketQ_h) > 0 || uxQueueMessagesWaiting(ReadyWaveformPacketQ_h) > 0 || (xEventGroupGetBits(sysEvent_h) & PROCESSING_BIT) == PROCESSING_BIT){
                    if(xQueueReceive(ReadyWaveformPacketQ_h, &pidx, 50)){
                        // We have a ready waveform packet waiting, transmit
                        transmit_data(pidx, WF);
                        xQueueSend(FreeWaveformPacketQ_h, &pidx, 0); // Send back to processing that this index is ready again
                    }
                    if(xQueueReceive(ReadyFeaturePacketQ_h, &pidx, 50)){
                        // We have a ready feature packet waiting, transmit
                        transmit_data(pidx, FEAT);
                        xQueueSend(FreeFeaturePacketQ_h, &pidx, 0); // Send back to processing that this index is ready again
                    }
                    mqtt_client.loop(); 
                }
                mqtt_client.disconnect(); // Force disconnect
                vTaskDelay(pdMS_TO_TICKS(200));
                xEventGroupClearBits(wifiEvent_h, WIFI_DATA_TRANSMISSION_BIT);
            }
            WiFi.disconnect(); // Event bit for this task is cleared in WiFi event callback
        }
        xEventGroupClearBits(sysEvent_h, DATA_TRANSMIT_BIT);
    }
}

void task_housekeeping(void* param){
    float battery_level;
    struct ble_packet ble_hk_packet;
    for(;;){
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY); // BLOCK - wait for task manager notification
        digitalWrite(LED_BUILTIN, HIGH);
        xEventGroupSetBits(wifiEvent_h, WIFI_TIME_SYNC_BIT);
        xTaskNotifyGive(transmitTask_h);
        xTaskNotifyGive(bleTask_h);
         
        battery_level = current_battery(); // Poll battery
        ble_hk_packet.battery_level = battery_level;
        ble_hk_packet.packet_type = BLE_HK;
        xQueueSend(bleQueue_h, &ble_hk_packet, 0); // Send to BLE task to transmit
        
        digitalWrite(LED_BUILTIN, LOW);
        xEventGroupClearBits(sysEvent_h, HOUSEKEEPING_BIT);
    }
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
    static uint64_t curr_ecg_ptime = 0;
    static bool have_ecg_ptime = false;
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
                    ecg_debug_json["ECG"] = (myECG.rpeak_state == UNSTABLE) ? 0 : myECG.ds_sample;
                    String ecg_data;
                    serializeJson(ecg_debug_json, ecg_data);
                    mqtt_client.publish("seambp/uah/debug_ecg", ecg_data.c_str());
                    if(myECG.ecg_features_ready){
                        myECG.ecg_features_ready = false;
                        curr_ecg_ptime = myECG.curr_abs_peak_time;
                        have_ecg_ptime = true;
                        // CSV for ML: ECG,abs_peak_time,rr_interval_ms,heart_rate,hrv_ms,r_peak_amplitude,baseline_amplitude
                        // Serial.printf("ECG,%llu,%u,%d,%.1f,%u,%lld\n",
                        //     myECG.curr_abs_peak_time,
                        //     myECG.ECG_Features.rr_interval_ms,
                        //     myECG.curr_heart_rate_bpm,
                        //     myECG.curr_hrv_ms,
                        //     myECG.ECG_Features.r_peak_amplitude,
                        //     (long long)myECG.ECG_Features.baseline_amplitude);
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
        // CSV for ML: PPG_<wl>,pulse_midt,ppg_hr,ppg_rr_int,pulse_st,pulse_midt,pulse_endt,pulse_height,pulse_width,ptt,pat
        // PTT/PAT = -1 when no valid ECG reference
        if (ppg_950.features_ready){
            int64_t ptt950 = -1, pat950 = -1;
            if (have_ecg_ptime && ppg_950.pulse_midt >= curr_ecg_ptime) {
                int64_t ptt = (int64_t)ppg_950.pulse_midt - (int64_t)curr_ecg_ptime;
                if (ptt <= 450) { ptt950 = ptt; pat950 = (int64_t)ppg_950.pulse_st - (int64_t)curr_ecg_ptime; }
            }
            ppg_950.features_ready = false;
            // Serial.printf("PPG_950,%llu,%d,%llu,%llu,%llu,%llu,%llu,%llu,%lld,%lld\n",
            //     ppg_950.pulse_midt, ppg_950.ppg_hr,
            //     ppg_950.ppg_rr_int, ppg_950.pulse_st,
            //     ppg_950.pulse_midt, ppg_950.pulse_endt,
            //     ppg_950.currentFeatures.pulse_height, ppg_950.currentFeatures.pulse_width_ms,
            //     (long long)ptt950, (long long)pat950);
        }
        if (ppg_810.features_ready){
            int64_t ptt810 = -1, pat810 = -1;
            if (have_ecg_ptime && ppg_810.pulse_midt >= curr_ecg_ptime) {
                int64_t ptt = (int64_t)ppg_810.pulse_midt - (int64_t)curr_ecg_ptime;
                if (ptt <= 450) { ptt810 = ptt; pat810 = (int64_t)ppg_810.pulse_st - (int64_t)curr_ecg_ptime; }
            }
            ppg_810.features_ready = false;
            // Serial.printf("PPG_810,%llu,%d,%llu,%llu,%llu,%llu,%llu,%llu,%lld,%lld\n",
            //     ppg_810.pulse_midt, ppg_810.ppg_hr,
            //     ppg_810.ppg_rr_int, ppg_810.pulse_st,
            //     ppg_810.pulse_midt, ppg_810.pulse_endt,
            //     ppg_810.currentFeatures.pulse_height, ppg_810.currentFeatures.pulse_width_ms,
            //     (long long)ptt810, (long long)pat810);
        }
        if (ppg_670.features_ready){
            int64_t ptt670 = -1, pat670 = -1;
            if (have_ecg_ptime && ppg_670.pulse_midt >= curr_ecg_ptime) {
                int64_t ptt = (int64_t)ppg_670.pulse_midt - (int64_t)curr_ecg_ptime;
                if (ptt <= 450) { ptt670 = ptt; pat670 = (int64_t)ppg_670.pulse_st - (int64_t)curr_ecg_ptime; }
            }
            ppg_670.features_ready = false;
            // Serial.printf("PPG_670,%llu,%d,%llu,%llu,%llu,%llu,%llu,%llu,%lld,%lld\n",
            //     ppg_670.pulse_midt, ppg_670.ppg_hr,
            //     ppg_670.ppg_rr_int, ppg_670.pulse_st,
            //     ppg_670.pulse_midt, ppg_670.pulse_endt,
            //     ppg_670.currentFeatures.pulse_height, ppg_670.currentFeatures.pulse_width_ms,
            //     (long long)ptt670, (long long)pat670);
        }
        
        //Serial.printf("Total time for task: %d\n", millis() - start_time);
        vTaskDelay(pdMS_TO_TICKS(10));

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
    uint8_t reg_val;
    for(;;){
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY); // Block here

        // Determine interrupt source (in the future)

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
            // Serial.printf("Current sample tag: %d\n", raw_sample.tag);
            switch(raw_sample.tag){
                case MAX86174_TAG_MEAS1_PPG2: 
                    curr_frame.wl_950_val = raw_sample.val; 
                    ready_950 = true;
                break;
                case MAX86174_TAG_MEAS2_PPG2: 
                    curr_frame.wl_810_val = raw_sample.val;
                    ready_810 = true;
                break;
                case MAX86174_TAG_MEAS6_PPG2: 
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
    // Wakes up high priority task when frame is complete or if we get a threshold
    // May need to keep in mind that timing isn't perfect
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    vTaskNotifyGiveFromISR(ppgAcqTask_h, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

void transmit_data(uint8_t idx, enum packet_t packet_type){
    bool status;
    static byte wf_byte_stream[SeamWaveformPacket_size];
    static byte feat_byte_stream[SeamFeaturePacket_size];
    SeamFeaturePacket* feat_p;
    SeamWaveformPacket* wf_p;
    pb_ostream_t pb_stream_wf;
    pb_ostream_t pb_stream_feat;
    switch(packet_type){
        case WF:
            wf_p = &waveform_packets[idx];
            pb_stream_wf = pb_ostream_from_buffer(wf_byte_stream, SeamWaveformPacket_size);
            status = pb_encode(&pb_stream_wf, SeamWaveformPacket_fields, wf_p);
            if(!status){
                Serial.printf("TRANSMIT TASK: Error encoding protobuf\n");
                return;
            } else {
                Serial.printf("TRANSMIT TASK: Encoded Waveform Protobuf, bytes written: %d\n", pb_stream_wf.bytes_written);
            }
            mqtt_client.publish("seambp/uah/seam_waveforms", wf_byte_stream, pb_stream_wf.bytes_written);
        break;

        case FEAT:
            feat_p = &feature_packets[idx];
            pb_stream_feat = pb_ostream_from_buffer(feat_byte_stream, SeamFeaturePacket_size);
            status = pb_encode(&pb_stream_feat, SeamFeaturePacket_fields, feat_p);
            if(!status){
                Serial.printf("TRANSMIT TASK: Error encoding protobuf\n");
                return;
            } else {
                Serial.printf("TRANSMIT TASK: Encoded Feature Protobuf, bytes written: %d\n", pb_stream_feat.bytes_written);
            }
            mqtt_client.publish("seambp/uah/seam_features", feat_byte_stream, pb_stream_feat.bytes_written);
        break;
    }
}

void wifi_event_handler(WiFiEvent_t event){
    // Asynchronous callback for when particular WiFi events occur

    switch(event){
        case ARDUINO_EVENT_WIFI_STA_CONNECTED:
            // Serial.printf("WIFI CALLBACK: Device connected to network ->");
            // Serial.println(ssid);
        break;

        case ARDUINO_EVENT_WIFI_STA_GOT_IP:
            Serial.printf("WIFI CALLBACK: Connected, device got IP ->");
            Serial.println(WiFi.localIP());
            #if DEBUG != 1
                xTaskNotifyGive(transmitTask_h); // Notify transmit task that WiFi is up and running
            #endif
            
        break;

        case ARDUINO_EVENT_WIFI_STA_DISCONNECTED:
            Serial.printf("WIFI CALLBACK: Device disconnected from network ->");
            Serial.println(ssid);
            //Serial.println("Clearing DATA_TRANSMIT_BIT event bit");
            xEventGroupClearBits(sysEvent_h, DATA_TRANSMIT_BIT);
        break;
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
        // Serial.printf("SETUP: Battery not connected!\n");
    } else {
        // Serial.printf("SETUP: Battery monitor online!\n");
    }
    Wire.setClock(I2C_SPEED_FAST); // Reset the speed if sensor drivers overrode them
}


void ble_init(){
    Serial.printf("SETUP: Initializing BLE core...\n");
    NimBLEDevice::init("SEAM-BP Sensor");

    // Only set up advertising since we are using a beacon
    advertising = NimBLEDevice::getAdvertising();
    advertising->setName("SEAM-BP Sensor");
    advertising->enableScanResponse(true); // Disable since battery powered?
    advertising->setMinInterval(200);
    advertising->setMaxInterval(400);
    //advertising->start();
    NimBLEDevice::deinit(false);
    // Serial.printf("SETUP: BLE initialized\n");
}


void gpio_init(){
    // Initialize all GPIO peripherals for the device

    // MAX86174A
    // I2C pins initialized in driver
    // Interrupt pin here
    pinMode(PIN_PPG_RDY, INPUT_PULLUP); // A2 (16) INTB pin, used for frame ready

    // ADS1219
    pinMode(PIN_ECG_RDY, INPUT_PULLUP); // (13) Ready pin (attached to interrupt for acquisition)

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
        // Serial.println("PPG sensor not found.");
        delay(500);
    }
    ppg_sensor->setup();
    #if DEBUG == 1
    // Serial.println("PPG module initialized.");
    #endif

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
	Serial.print("TRANSMIT TASK: Getting local time from server...");
	
	struct tm time_info;
	// 10 retries to get local time from server
	for(int i=0; i<10; i++){
		if(getLocalTime(&time_info)){
			Serial.print("TRANSMIT TASK: Synced!\n");
			return;
		} else {
			vTaskDelay(pdMS_TO_TICKS(200));
			Serial.print(".");
		}
	}
	Serial.printf("TRANSMIT TASK: ERROR -> Failed to sync time\n");
}

void ecg_wakeup(){
    xSemaphoreTake(i2c_lock, portMAX_DELAY); // BLOCK - wait for i2c bus to be available
    myECG.ads1219.startSync(); // Wake up ADS1219 and start conversions
    xSemaphoreGive(i2c_lock);
    Serial.printf("PROCESSING: Powering up ADS1219's conversions\n");
}

void ecg_sleep(){
    myECG.prev_rpeak_state = myECG.rpeak_state;
    myECG.rpeak_state = WAKE;
    xSemaphoreTake(i2c_lock, portMAX_DELAY); // BLOCK - wait for i2c bus to be available
    myECG.ads1219.powerDown();
    xSemaphoreGive(i2c_lock);
    Serial.printf("PROCESSING: Powering down ADS1219's conversions\n");
}


void loop() { /* NOTHING HERE, RTOS SCHEDULER HANDLES */ }







