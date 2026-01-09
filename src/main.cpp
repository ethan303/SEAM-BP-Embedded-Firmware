#include <Arduino.h>
#include "WiFi.h"
#include "WiFiClientSecure.h"
#include <HTTPClient.h>
#include "time.h"
#include "../lib/ECG.h"	// include library for ECG
#include "../lib/PPG.h"
#include "FreeRTOS.h"
#include <HardwareSerial.h>

#define DEBUG 1

#define SCK_PIN 36
#define MOSI_PIN 35
#define MISO_PIN 37
#define TEST_LED 11
#define RXPIN 38 // Main controller will only be receiving
#define TXPIN 39
#define PPG_WIN_LEN 1250


// WiFi Credentials:
#define ssid "Student5"
#define password "Go Chargers!"
const char* ntpServer = "pool.ntp.org";
bool led_state = false;
bool led_state2 = false;
bool wifi_reconnect = false;
uint32_t feature_idx = 0;
float bat_lvl = 0;
int32_t* mlECG_start_ptr = NULL;
float* mlPPG_start_ptr = NULL;
float ppg_window_buffer[PPG_WIN_LEN];
volatile bool ppg_window_ready = false;


bool oneshotML = true;

bool ppg_transmit = false;
bool ecg_transmit = false;

struct ecg_features {
	int32_t heart_rate;
	float rr_interval;
	uint32_t r_peak_time;
	int32_t r_peak_amplitude;
	int32_t bl_amplitude;
	int32_t j_point_amplitude;
	float hrv;
};

struct feature_packet {
  int32_t heart_rate;
  float hrv;
  unsigned long long ptt; // Put dummy value in for PTT now
  uint64_t rp_time;
};

struct ppg_feature_packet {	
  unsigned long long pw;
  unsigned long long ph;
  unsigned long long rr_interval;
  unsigned long long ps_t;
  unsigned long long pm_t; // Take PM time for PTT
  unsigned long long pe_t;
};
TaskHandle_t ecgAcqTask_h;
TaskHandle_t procTask_h;
TaskHandle_t connTask_h;
TaskHandle_t ppgAcqTask_h;
QueueHandle_t xEcgQueue;
QueueHandle_t xFeatureQueue; // comes from procTask to connectionTask
QueueHandle_t xECGMLQueue;
QueueHandle_t xPPGMLQueue;
QueueHandle_t xPPGQueue;
void sendSerialECG(uint32_t timestamp, int32_t bpf_filt, int32_t raw, int32_t integrated, int32_t marked);
uint8_t msg[SERIAL_LENGTH];

feature_packet feature_buf[5]; // Length of 5 for now
ppg_feature_packet ppg_features;

enum MAIN_STATE {INIT, READY, RUN};
struct timing_t {
	uint8_t hour = 0;
	uint8_t min = 0;
	uint8_t sec = 0;
	uint16_t ms = 0;
};

hw_timer_t* timer = NULL;
unsigned long long current_time;
struct ecg_features ecg_params;
uint32_t start_time;
uint32_t total_time;
uint8_t delay_ecg;
bool show_time = false;
bool check_data = false;
bool init_sync = false;
int32_t ml_ecg_buf[1250];
float ml_ppg_buf[1250];


void wifiInit();
void timeSync();
void sendFeatures();
//void IRAM_ATTR timingISR();
void IRAM_ATTR ecgAcquireISR();
void process(void*);
void ecgAcquire(void*); // This is only needed for acquisition of ECG
void connections(void*);
void ppgAcquire(void*);
void sendML();

ECG myECG;
PPG myPPG;

char debug_mode;
char ppg_config;

void setup() {
	
	Serial.begin(460800);
	delay(5000);

	
	delay(1000);
    #if DEBUG
        Serial.print("Debug mode activated, please enter 'p' or 'f' for Plotting or Feature printing: ");
        bool done = false;
        while(!done){
            if(Serial.available() > 0){
                debug_mode = Serial.read();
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
        }
        done = false;
        Serial.print("Please enter a number 1-5 for PPG configuration: ");
        while(!done){
            if(Serial.available() > 0){
                ppg_config = Serial.read();
                Serial.println(ppg_config);
                switch(ppg_config){
                    case '0':
                    case '1':
                        Serial.printf("\nEntered configuration: %c, initializing PPG sensor...\n", ppg_config);
                    break;

                    default:
                        Serial.print("\nNumber out of range or invalid input, try again: ");
                    break;
                }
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


	//myECG.begin();

    myPPG.begin();
	
	

	// Create RTOS tasks (stack sizes are a guess for now...)
	xEcgQueue = xQueueCreate(ECG_LEN, sizeof(ecg_features));
	xPPGQueue = xQueueCreate(1, sizeof(feature_packet));
	xECGMLQueue = xQueueCreate(1, sizeof(int32_t*)); // Passing pointer now to entire static buffer now
	xPPGMLQueue = xQueueCreate(1, sizeof(float*)); // Do size of 5 for now

	xFeatureQueue = xQueueCreate(5, sizeof(feature_packet)); // Do size of 5 for now
	xTaskCreate(process, "ProcessingTask", 10240, NULL, 19, &procTask_h);
	xTaskCreate(ecgAcquire, "ECGAcquireTask", 4000, NULL, 20, &ecgAcqTask_h);
	xTaskCreate(ppgAcquire, "PPGAcquireTask", 12000, NULL, 5, &ppgAcqTask_h);
	
	//attachInterrupt(digitalPinToInterrupt(DRDY_PIN), ecgAcquireISR, FALLING);

	for(int i=0; i<20; i++){
		// Flash LED to signal full READY
		digitalWrite(LED_BUILTIN, HIGH);
		delay(50);
		digitalWrite(LED_BUILTIN, LOW);
		delay(50);
	}
  
}

 int32_t ecgRawSample;
    // Initialize ppg_sample outside the loop so it "remembers" the last value
    // (Sample-and-Hold behavior)
    float ppg_sample = 0.0;

void process(void* param){
   
    
    for(;;){ 
        

        // Handle debug configurations

        myPPG.update();

        // Drain the queue of all ECG samples that arrived during the last 20ms
        while(xQueueReceive(xEcgQueue, &ecgRawSample, 0) == pdTRUE){ 
            
            myECG.update(ecgRawSample);

            
        }

        vTaskDelay(pdMS_TO_TICKS(15)); // Wait 20ms before next batch
    }
}

void ecgAcquire(void* param){
	const TickType_t xBlockTime = pdMS_TO_TICKS(500);
	uint32_t ulNotifiedValue;
	for(;;){ // Do safe SPI transaction here when awoken from ISR
		ulNotifiedValue = ulTaskNotifyTake(pdFALSE, xBlockTime);
		if(ulNotifiedValue > 0){ // woke up due to an isr?
			ADS1293::Samples ecg_data = myECG.ecg->getECGData();
			if(ecg_data.ok){
				xQueueSend(xEcgQueue, &(ecg_data.ch1), 0);
			}
		}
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

void IRAM_ATTR ecgAcquireISR(){ // ISR for ECG acquisition at 400Hz
	// DO NOT do SPI transactions in ISR. Instead, wake high priority task
	BaseType_t xHigherPriorityTaskWoken = pdFALSE;
	vTaskNotifyGiveFromISR(ecgAcqTask_h, &xHigherPriorityTaskWoken);
	portYIELD_FROM_ISR(xHigherPriorityTaskWoken); // Called if acqTask is higher priority
}



void wifiInit(){
	Serial.print("Connecting to WiFi network..");
	WiFi.begin(ssid, password);
	vTaskDelay(pdMS_TO_TICKS(3000)); // Delay
	if(WiFi.status() != WL_CONNECTED){
		// Connection failed, schedule another one
		Serial.printf("Connection failed, retrying later...\n");
		wifi_reconnect = true;
	} else {
		Serial.print("Connected!\n");
	}
	
}


void timeSync(){
	// Synchronize time
	Serial.print("Getting local time from server...");
	configTime((-5*3600), 0, ntpServer);
	struct tm time_info;
	time_t curr_time;
	// 10 retries to get local time from server
	for(int i=0; i<10; i++){
		if(getLocalTime(&time_info)){
			time(&curr_time);
			while(curr_time < 100000){
				time(&curr_time);
				delay(1000);
			}
			Serial.printf("Time synced.\n");
			current_time = (uint64_t)curr_time * 1000; // Convert to ms
			init_sync = true;
			return;
		} else {
			delay(500);
			Serial.print(".");
		}
	}
	Serial.printf("Error: Failed to sync time\n");
}





