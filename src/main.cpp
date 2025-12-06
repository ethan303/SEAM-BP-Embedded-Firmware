#include <Arduino.h>
#include "WiFi.h"
#include "WiFiClientSecure.h"
#include <HTTPClient.h>
#include "time.h"
#include "../lib/ECG.h"	// include library for ECG
#include "../lib/PPG.h"
#include "FreeRTOS.h"

const char* rootCACertificate PROGMEM = R"EOF(
-----BEGIN CERTIFICATE-----
MIIFWjCCA0KgAwIBAgIRALfJ0HkqhR4oKWbI6GfWvNswDQYJKoZIhvcNAQELBQAw
TzELMAkGA1UEBhMCVVMxEzARBgNVBAoTCkdvb2dsZSBMTEMxJzAlBgNVBAMTHkdv
b2dsZSBUcnVzdCBTZXJ2aWNlcyBSb290IFI0MB4XDTIzMTExNTAwMDAwMFoXDTI4
MDExNTAwMDAwMFowTzELMAkGA1UEBhMCVVMxEzARBgNVBAoTCkdvb2dsZSBMTEMx
JzAlBgNVBAMTHkdvb2dsZSBUcnVzdCBTZXJ2aWNlcyBSb290IFI0MIICIjANBgkq
hkiG9w0BAQEFAAOCAg8AMIICCgKCAgEA1ZtJ4mdK6LkKBA8btSExXJZzz2yQGZ15
2pjsOjQ8UdK2L8rJz8fWGVZIr2Njf8k3CGKSHz41F0h4A1n9K9xMbvUvWRrbQi8Z
psI8hv6fYzF0oyWgtUOj4KUF9SwiUuU2jcZ+F7UpvRDEm5IcznTGUxj1jQZ7dYgQ
FxrKkeNCbV0vxQW2G6/gnv1RrEq/o2tR4r3k6hWnK4C3+FQO0tAPdEd+bX7gv2rK
uQJ2OYIUz5UdX3jMShccRjQ8QSY22rf9B77y5aI69nC9N5gEht1TKoX0Ey+TkY+W
xFbnG1Wob0YzprytU2zFYxqK8K2xG5AY1yD7ydymlp0e0IKYo0SfwXb+1WfC8ZyA
aA8xBqM5Q1DncAgzYp/q5B6AH1vU2f6AVX9sTDeM1dr6p5fXTwGqZVXvnEDEQyZ/
YBrGlnQFZe6F+j3H1nB+8VNxG4N3bflvYcOaGZMGvAdMZz+MCyH+cbMBdZjPf8t3
z7Rlz0Vxue2B2Zf9FZP0Qge0Zq+XWEx7TRZLpfJ0Gv3vTBjyo1E+J6O/0ZikYJEm
5HhOt7pCN1i1Hbqos6kJmQogWn0kQZK0V+AS6TUK2JvYbd6YyysuM9RIE70CPTvI
bAp1RfhmE2uD6fBDv4SDFqzGHwvK7f2B7wzVxMb3PUAnDTYe0L9RaxFBRzSXoTgD
L/jArC6KvvkCAwEAAaNCMEAwDwYDVR0TAQH/BAUwAwEB/zAdBgNVHQ4EFgQUMVn9
iA/7cK/obDvxEH6vC7z4O8MwDgYDVR0PAQH/BAQDAgGGMA0GCSqGSIb3DQEBCwUA
A4ICAQCNl3FlQW6v3PRx1JZb4yV0Fu2UxAZzTSmTBi9MR7Mw4B8Kz4mR8eT7y4uJ
ezfO+5myxZBfOmChvR9+DwDPOYplQzQ8RthQhUJXKYzKdnULs0rHwz4MgEyVrCpn
TQiypDa0OEU2SkYq4eq7O7l2VNRaz6P8T3NYlA0dU2vuvDeKk5mhtY6gUVh2JRbw
pE5kQdkVupE2bE2w6AO0byMQyx7E0QH4l4mfIX01DHZwZmzC8p66jB0HWZBbhS7B
FTaD+qU+0WXqVUXb9K+wbp1v92BvqR1UAvt5Bb4wQ1lT/H1M/cZMQ3czR/b6xoeF
sLJGEbAk9bGHD1dHt5lmuaK+nqhaVvXz9Tgq9kh6Cwl3BtWPeUlUyiMAYz3mU0xz
eEKT1aIkM0gYUyNacv3GQzENek3Qn3coocHKhxF4ZeRkpG7+I9iB9ZKuxGxr5RhE
rPkKkHuZXQzF6L8yoMg02k8pRrV1DE7mSKGRCYrf2P/VFvW8zKhffOthMy9mc98b
yRdzACnCvwW5cufIfUgqZMiOa08rxYCVqqFYNarP0MG4hE4hV2gMth67QTVVtHc2
69o7J3Ka1QThZ8T/H1RfM5JokvEsmqix2zANkXkZYDU8TegQ7l+DlYX/PZ8HDeE5
faIPqvH4Xc7D48uV03V+S6nufjPqTwlGR0kJdLEuFTEFWrM0FQ==
-----END CERTIFICATE-----
)EOF";

const char* endpoint = "https://seambp-post-vitals-n5tnnlmoxq-uc.a.run.app";

#define SCK_PIN 36
#define MOSI_PIN 35
#define MISO_PIN 37
#define TEST_LED 11

#define DEBUG 0
// WiFi Credentials:
#define ssid "ATT9ZCz63e"
#define password "t883ps9wxyub"
const char* ntpServer = "pool.ntp.org";
bool led_state = false;
bool led_state2 = false;
bool wifi_reconnect = false;
uint32_t feature_idx = 0;

struct ecg_features {
	int32_t heart_rate;
	float rr_interval;
	uint32_t r_peak_time;
	int32_t r_peak_amplitude;
	int32_t bl_amplitude;
	int32_t j_point_amplitude;
	float hrv;
};

struct ecg_feature_packet {
  int32_t heart_rate;
  float hrv;
  int32_t ptt; // Put dummy value in for PTT now
};
TaskHandle_t acqTask_h;
TaskHandle_t procTask_h;
TaskHandle_t connTask_h;
QueueHandle_t xEcgQueue;
QueueHandle_t xFeatureQueue; // comes from procTask to connectionTask




ecg_feature_packet feature_buf[5]; // Length of 5 for now

enum MAIN_STATE {INIT, READY, RUN};
struct timing_t {
	uint8_t hour = 0;
	uint8_t min = 0;
	uint8_t sec = 0;
	uint16_t ms = 0;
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
void sendFeatures();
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
		Serial.printf("Error creating ECG RTOS Queue\n");
		return;
	}

	xFeatureQueue = xQueueCreate(5, sizeof(ecg_feature_packet)); // Do size of 5 for now
	if(xEcgQueue == NULL){
		// Error creating the queue
		Serial.printf("Error creating ECG Feature RTOS Queue\n");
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
	uint32_t start_time;
	uint16_t samp_count = 0;
	for(;;){ // Inf loop
		// Get samples from PPG & ECG FIFO
			#if DEBUG
				Serial.printf("[DEBUG] Updating ECG & PPG\n");
			#endif
			check_data = false;
			//myPPG.update();
			start_time = micros();
			samp_count = 0;
			while(xQueueReceive(xEcgQueue, &ecgRawSample, 0) == pdTRUE){ // Wrapping ECG updates using main code RTOS queue
				// Serial.printf("Receiving sample in process from xEcgQueue");
				samp_count++;
				//Serial.printf("Sample count in process task: %d\n", samp_count);
				myECG.update(ecgRawSample);
			}
			//Serial.printf("Total processing time for %d samples: %d\n", samp_count, micros()-start_time);
			
			if(myECG.feature_ready){
				// ECG library signaled features ready, send to transmit task
				myECG.feature_ready = false; // Let library set again
				Serial.printf("Read feature ready, sending to connection task...\n");
				xQueueSend(xFeatureQueue, &(myECG.ECG_feature_packet), 0);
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
				//Serial.printf("Attempting WiFi connection...\n");
				WiFi.begin(ssid, password);
			}
		} else { // No waiting event
			if(WiFi.status() != WL_CONNECTED){
				// Schedule reconnect
				//Serial.printf("WiFi not connected, attempting reconnection...\n");
				wifi_reconnect = true;
			}
		}

		// Now check if it's time to run (or if have data)
		// SENDING ON EVERY HEARTBEAT RIGHT NOW
		while(xQueueReceive(xFeatureQueue, &feature_buf[feature_idx], 0) == pdTRUE){
			// I have data from processing Task to transmit, let me put it in buffer for now
			Serial.printf("Received feature packet from process task, adding to buffer\n");
			
			feature_idx = (feature_idx + 1) % 5; // Circular buffer increment
		}

		if(feature_idx % 4 == 0){
			// full, so send latest just for testing
			Serial.printf("Sending features...\n");
			sendFeatures();
		}
		vTaskDelay(pdMS_TO_TICKS(300));
	}
}

void loop() { /* NOTHING HERE, RTOS SCHEDULER HANDLES */}

void sendFeatures(){
	// Send just ECG for now
	// Form the JSON!
	JsonDocument feature_json;
	int index_to_send = (feature_idx - 1 + 5) % 5;
	feature_json["timestamp"] = 0;
	feature_json["heart_rate"] = feature_buf[index_to_send].heart_rate;
	feature_json["hrv"] = feature_buf[index_to_send].hrv;
	feature_json["ptt"] = 0; // Testing

	String body;
	serializeJson(feature_json, body);

	// Serial.print("Sending json: ");
	// Serial.println(body);

	WiFiClientSecure client;
	client.setCACert(rootCACertificate);
	client.setTimeout(15000);
	client.setInsecure();
	client.setHandshakeTimeout(30);

	HTTPClient https;
	https.begin(client, endpoint);
	https.addHeader("Content-Type", "application/json");
  	https.setTimeout(60000);

	Serial.println("\nSending data to /post_vitals...");
	int code = https.POST(body);

	if (code == HTTP_CODE_OK) {
		Serial.println("Transmission successful!");
	} else {
		Serial.printf("Failed transmission with code: %d ", code);
		Serial.println(https.errorToString(code));
	}

	Serial.println("Server response:");
	Serial.println(https.getString());
	https.end();
}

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





