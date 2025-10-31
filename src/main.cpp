#include <Arduino.h>
#include "WiFi.h"
#include "time.h"
#include "../lib/ECG.h"	// include library for ECG
#include "../lib/PPG.h"

#define DRDY_PIN 6
#define CSB_PIN 5
#define SCK_PIN 36
#define MOSI_PIN 35
#define MISO_PIN 37
#define TEST_LED 11
#define FILT_MAX 28 // Let's say 28 coefficients for now

// WiFi Credentials:
#define ssid "Student5"
#define password "Go Chargers!"
const char* ntpServer = "pool.ntp.org";
bool led_state = false;
bool led_state2 = false;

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
bool check_ppg = false;

void wifi_init();
void time_sync();
void IRAM_ATTR timingISR();
void IRAM_ATTR ecgAcquireISR();

ECG myECG;
PPG myPPG;

void setup() {
	Serial.begin(115200);
	delay(5000);
	Serial.println("SEAM-BP device online, initializing peripherals...");
	pinMode(TEST_LED, OUTPUT);
	pinMode(LED_BUILTIN, OUTPUT);
	pinMode(DRDY_PIN, INPUT);
	digitalWrite(TEST_LED, LOW);
	digitalWrite(LED_BUILTIN, LOW);
	timer = timerBegin(0, 80, true);

	//wifi_init();
	//if(WiFi.status() == WL_CONNECTED){ // NTP sync if connected
	//	time_sync();
	//}
	
  	// Init ISRs
	attachInterrupt(digitalPinToInterrupt(DRDY_PIN), &ecgAcquireISR, FALLING); // sensor drives DRDY LOW when sample ready
	timerAttachInterrupt(timer, &timingISR, true);
	
	// Init timer
	timerAlarmWrite(timer, 100000, true);
	timerAlarmEnable(timer); // STARTS INTERRUPTS

	Serial.println("Initiating timing test for sensor init...");
	start_time = esp_timer_get_time();
	//ecg_init();
	//myECG.begin(); 
	myPPG.begin();
	Serial.printf("Total time: %d\n", esp_timer_get_time() - start_time);

  
}

void loop() {

	// Get samples from PPG fifo
	if(check_ppg){
		check_ppg = false;
		myPPG.update();
	}

	//myECG.update();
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

	// Also set check_ppg flag to check ppg fifo
	check_ppg = true;
	current_time.ms += 100;
}

void IRAM_ATTR ecgAcquireISR(){ // ISR for ECG acquisition at 2kHz
	delay_ecg++;
	if(delay_ecg % 100 == 0){
		digitalWrite(LED_BUILTIN, led_state2);
		led_state2 = !led_state2;
	}
}

void wifi_init(){
	Serial.print("Connecting to WiFi network..");
	WiFi.begin(ssid, password);
	while(WiFi.status() != WL_CONNECTED){ Serial.print("."); delay(1000);}
	Serial.print("Connected!\n");
}


void time_sync(){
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
