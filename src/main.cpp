#include <Arduino.h>
#include "WiFi.h"
#include "WiFiClientSecure.h"
#include "time.h"
#include "../lib/ECG.h"	// include library for ECG
#include "../lib/PPG.h"
#include "FreeRTOS.h"

#define SCK_PIN 36
#define MOSI_PIN 35
#define MISO_PIN 37
#define TEST_LED 11

#define DEBUG 0
// WiFi Credentials:
#define ssid "Student5"
#define password "Go Chargers!"
const char* ntpServer = "pool.ntp.org";
bool led_state = false;
bool led_state2 = false;
bool wifi_reconnect = false;

TaskHandle_t acqTask_h;
TaskHandle_t procTask_h;
TaskHandle_t connTask_h;
QueueHandle_t xEcgQueue;



enum MAIN_STATE {INIT, READY, RUN};
struct timing_t {
	uint8_t hour = 0;
	uint8_t min = 0;
	uint8_t sec = 0;
	uint16_t ms = 0;
};

struct ecg_features {
	uint16_t rr_int;
	uint32_t r_peak;
	uint32_t time_peak;
	uint32_t baseline;
};

hw_timer_t* timer = NULL;
struct timing_t current_time;
struct ecg_features ecg_params;
uint32_t start_time;
uint32_t total_time;
uint8_t delay_ecg;
bool show_time = false;
bool check_data = false;


void wifiInit();
void timeSync();
void IRAM_ATTR timingISR();
void IRAM_ATTR ecgAcquireISR();
void process(void*);
void acquire(void*); // This is only needed for acquisition of ECG
void connections(void*);

ECG myECG;
PPG myPPG;


void setup() {
	Serial.begin(115200);
	delay(5000);
	Serial.println("SEAM-BP device online, initializing peripherals...");
	pinMode(TEST_LED, OUTPUT);
	pinMode(LED_BUILTIN, OUTPUT);
	digitalWrite(TEST_LED, LOW);
	digitalWrite(LED_BUILTIN, LOW);
	timer = timerBegin(0, 80, true);
	timerAttachInterrupt(timer, &timingISR, true);
	timerAlarmWrite(timer, 20000, true);
	timerAlarmEnable(timer); // STARTS INTERRUPTS

	
	//myPPG.begin();
	myECG.begin(); 

	

	// Create RTOS tasks (stack sizes are a guess for now...)
	xEcgQueue = xQueueCreate(ECG_LEN, sizeof(int32_t));
	if(xEcgQueue == NULL){
		// Error creating the queue
		Serial.printf("Error creating RTOS Queue\n");
		return;
	}
	xTaskCreate(process, "ProcessingTask", 10240, NULL, 5, &procTask_h);
	xTaskCreate(acquire, "ECGAcquireTask", 4000, NULL, 20, &acqTask_h);
	xTaskCreate(connections, "ConnectionTask", 6000, NULL, 5,  &connTask_h);
	
	attachInterrupt(digitalPinToInterrupt(DRDY_PIN), ecgAcquireISR, FALLING);

	for(int i=0; i<20; i++){
		// Flash LED to signal full READY
		digitalWrite(LED_BUILTIN, HIGH);
		delay(50);
		digitalWrite(LED_BUILTIN, LOW);
		delay(50);
	}
  
}

void process(void* param){
	int32_t ecgRawSample;
	for(;;){ // Inf loop
		// Get samples from PPG & ECG FIFO
			#if DEBUG
				Serial.printf("[DEBUG] Updating ECG & PPG\n");
			#endif
			check_data = false;
			//myPPG.update();

			while(xQueueReceive(xEcgQueue, &ecgRawSample, 10) == pdTRUE){ // Wrapping ECG updates using main code RTOS queue
				//Serial.printf("Receiving sample in process from xEcgQueue");
				myECG.update(ecgRawSample);
			}

			#if SENDSERIAL
				//sendSerial()
			#endif

		vTaskDelay(pdMS_TO_TICKS(20)); // 20 ms poll
		
	}
}

void acquire(void* param){
	const TickType_t xBlockTime = pdMS_TO_TICKS(500);
	uint32_t ulNotifiedValue;
	for(;;){ // Do safe SPI transaction here when awoken from ISR
		ulNotifiedValue = ulTaskNotifyTake(pdFALSE, xBlockTime);
		if(ulNotifiedValue > 0){ // woke up due to an isr?
			ADS1293::Samples ecg_data = myECG.ecg->getECGData();
			if(ecg_data.ok){
				xQueueSend(xEcgQueue, &(ecg_data.ch1), 0);
				//Serial.printf("Pushing sample in acquire to xEcgQueue");
			}

		}
		
	}
	
}

void connections(void* param){
	uint32_t schedule_counter = 0;
	wifiInit();
	if(WiFi.status() == WL_CONNECTED){
		timeSync(); // Sync time
	}
	for(;;){
		// Check if we need to schedule any reconnections
		if(wifi_reconnect){
			schedule_counter++; // Increment counter
			if(schedule_counter == 10){ // 5s for now
				schedule_counter = 0;
				wifi_reconnect = false;
				Serial.printf("Attempting WiFi connection...\n");
				WiFi.begin(ssid, password);
			}
		} else { // No waiting event
			if(WiFi.status() != WL_CONNECTED){
				// Schedule reconnect
				Serial.printf("WiFi not connected, attempting reconnection...\n");
				wifi_reconnect = true;
			}
		}

		vTaskDelay(pdMS_TO_TICKS(500));
	}
}

void loop() { /* NOTHING HERE, RTOS SCHEDULER HANDLES */}

void IRAM_ATTR timingISR(){ // ISR for handling timing
	digitalWrite(TEST_LED, led_state); // Just blink for now to test timer ISR execution timing
	led_state = !led_state;
	if(current_time.ms >= 1000){
		current_time.ms = current_time.ms % 1000;
		current_time.sec++;
		show_time = true;
		if(current_time.sec >= 60){
			current_time.sec = current_time.sec % 60;
			current_time.min++;
			if(current_time.min >= 60){
				current_time.min = current_time.min % 60;
				current_time.hour++; // Plan to sync every hour or so, so this is fine
			}

		}
	}

	// Also set check_ppg flag to check ppg & ecg fifo
	current_time.ms += 20;
}

void IRAM_ATTR ecgAcquireISR(){ // ISR for ECG acquisition at 400Hz
	// DO NOT do SPI transactions in ISR. Instead, wake high priority task
	BaseType_t xHigherPriorityTaskWoken = pdFALSE;
	vTaskNotifyGiveFromISR(acqTask_h, &xHigherPriorityTaskWoken);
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
	// 10 retries to get local time from server
	for(int i=0; i<10; i++){
		if(getLocalTime(&time_info)){
			current_time.hour = time_info.tm_hour;
			current_time.min = time_info.tm_min;
			current_time.sec = time_info.tm_sec;
			Serial.print("Synced!\n");
			Serial.printf("Current time: %d:%d:%d\n", current_time.hour, current_time.min, current_time.sec);
			return;
		} else {
			delay(500);
			Serial.print(".");
		}
	}
	Serial.printf("Error: Failed to sync time\n");
}




