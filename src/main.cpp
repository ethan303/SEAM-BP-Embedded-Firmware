#include <Arduino.h>
#include "WiFi.h"
#include "WiFiClientSecure.h"
#include <HTTPClient.h>
#include "time.h"
#include "../lib/ECG.h"	// include library for ECG
#include "../lib/PPG.h"
#include "FreeRTOS.h"
#include <HardwareSerial.h>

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

const char* MLrootCACertificate PROGMEM = R"EOF(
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


const char* feature_endpoint = "https://seambp-post-vitals-n5tnnlmoxq-uc.a.run.app";
#define PRINTSERIAL 1
#define SCK_PIN 36
#define MOSI_PIN 35
#define MISO_PIN 37
#define TEST_LED 11
#define RXPIN 38 // Main controller will only be receiving
#define TXPIN 39
#define PPG_WIN_LEN 1250

#define DEBUG 0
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

const char* ml_endpoint =
    "https://seambp-api-n5tnnlmoxq-uc.a.run.app/predict_bp";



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
HardwareSerial ppgUart(1);

void setup() {
	
	Serial.begin(460800);
	ppgUart.setRxBufferSize(16384);
	ppgUart.begin(460800, SERIAL_8N1, RXPIN, TXPIN);
	delay(5000);

	
	delay(1000);
	Serial.println("SEAM-BP device online, initializing peripherals...");
	pinMode(TEST_LED, OUTPUT);
	pinMode(LED_BUILTIN, OUTPUT);
	digitalWrite(TEST_LED, LOW);
	digitalWrite(LED_BUILTIN, LOW);
	timer = timerBegin(0, 80, true);
	// timerAttachInterrupt(timer, &timingISR, true);
	// timerAlarmWrite(timer, 20000, true);
	// timerAlarmEnable(timer); // STARTS INTERRUPTS

	myECG.begin(); 
	
	

	// Create RTOS tasks (stack sizes are a guess for now...)
	xEcgQueue = xQueueCreate(ECG_LEN, sizeof(ecg_features));
	xPPGQueue = xQueueCreate(1, sizeof(feature_packet));
	xECGMLQueue = xQueueCreate(1, sizeof(int32_t*)); // Passing pointer now to entire static buffer now
	xPPGMLQueue = xQueueCreate(1, sizeof(float*)); // Do size of 5 for now

	xFeatureQueue = xQueueCreate(5, sizeof(feature_packet)); // Do size of 5 for now
	//xTaskCreate(connections, "ConnectionTask", 16000, NULL, 5,  &connTask_h); // Go ahead and start connecting/syncing
	xTaskCreate(process, "ProcessingTask", 10240, NULL, 19, &procTask_h);
	xTaskCreate(ecgAcquire, "ECGAcquireTask", 4000, NULL, 20, &ecgAcqTask_h);
	//xTaskCreate(ppgAcquire, "PPGAcquireTask", 12000, NULL, 5, &ppgAcqTask_h);
	
	attachInterrupt(digitalPinToInterrupt(DRDY_PIN), ecgAcquireISR, FALLING);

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
        
        // Check if new PPG data exists. If so, update our "current" value.
        // We do this OUTSIDE the ECG loop so we don't block high-speed ECG processing.
        if(ppgUart.available() > 0){ 
            // parseFloat will read the next number. 
            // If multiple samples arrived, this loop ensures we get the latest one.
            float new_val = ppgUart.parseFloat();
			
            // Optional: Basic filter to ignore 0.0 or garbage if needed
            if(new_val != 0.0) {
                ppg_sample = new_val;
            }
        }

        // Drain the queue of all ECG samples that arrived during the last 20ms
        while(xQueueReceive(xEcgQueue, &ecgRawSample, 0) == pdTRUE){ 
            
            myECG.update(ecgRawSample);

            #if PRINTSERIAL
                // Send Every ECG sample. 
                // We pair it with the 'ppg_sample', which holds the LATEST valid PPG reading.
                //sendSerialECG(myECG.timestamp, myECG.ml_sample, (int32_t)ppg_sample, 0, 0);
            #endif
        }

        #if GETFEATURES
        if(myECG.feature_ready){
            myECG.feature_ready = false; 
            xQueueSend(xFeatureQueue, &(myECG.ECG_feature_packet), 0);
        }
        #endif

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

void sendSerialECG(uint32_t timestamp, int32_t bpf_filt, int32_t raw, int32_t integrated, int32_t marked){
  msg[0] = 0x55; // Header

  msg[1] = (uint8_t)(timestamp & 0xFF);
  msg[2] = (uint8_t)((timestamp >> 8) & 0xFF);
  msg[3] = (uint8_t)((timestamp >> 16) & 0xFF);
  msg[4] = (uint8_t)((timestamp >> 24) & 0xFF);

  msg[5] = (uint8_t)(bpf_filt & 0xFF);
  msg[6] = (uint8_t)((bpf_filt >> 8) & 0xFF);
  msg[7] = (uint8_t)((bpf_filt >> 16) & 0xFF);
  msg[8] = (uint8_t)((bpf_filt >> 24) & 0xFF);

  msg[9] = (uint8_t)(raw & 0xFF);
  msg[10] = (uint8_t)((raw >> 8) & 0xFF);
  msg[11] = (uint8_t)((raw >> 16) & 0xFF);
  msg[12] = (uint8_t)((raw >> 24) & 0xFF);

  msg[13] = (uint8_t)(integrated & 0xFF);
  msg[14] = (uint8_t)((integrated >> 8) & 0xFF);
  msg[15] = (uint8_t)((integrated >> 16) & 0xFF);
  msg[16] = (uint8_t)((integrated >> 24) & 0xFF);

  msg[17] = (uint8_t)(marked & 0xFF);
  msg[18] = (uint8_t)((marked >> 8) & 0xFF);
  msg[19] = (uint8_t)((marked >> 16) & 0xFF);
  msg[20] = (uint8_t)((marked >> 24) & 0xFF);


  msg[SERIAL_LENGTH-1] = msg[1];
  for(int i=2; i<SERIAL_LENGTH-1; i++){
    msg[SERIAL_LENGTH-1] = (byte) (msg[SERIAL_LENGTH-1] + msg[i]);
  }

  Serial.write(msg, SERIAL_LENGTH);

  Serial.flush();

}

void ppgAcquire(void* param){
    enum ParseState {
        STATE_SEARCH_HEADER,
        STATE_READ_LINE,
        STATE_READ_WINDOW
    };
    enum ParseState ppg_state = STATE_SEARCH_HEADER;
    
    char rxBuffer[100]; 
    int rxIndex = 0;
    int winSampleCount = 0; 

    // --- NEW: Processing Budget ---
    const int MAX_BYTES_PER_TICK = 32; // Only process 32 bytes per task switch
    int bytesProcessed = 0;

    for(;;){
        bytesProcessed = 0; // Reset budget

        // Loop only while we have budget AND data
        while(ppgUart.available() > 0 && bytesProcessed < MAX_BYTES_PER_TICK){
            
            char c = ppgUart.read();
            bytesProcessed++; // Deduct from budget

            // --- Existing State Machine Logic ---
            if(c == 'B'){
                bat_lvl = ppgUart.parseFloat();
                continue; 
            }

            switch(ppg_state){
                case STATE_SEARCH_HEADER:
                    if(c == 'F'){
                        ppg_state = STATE_READ_LINE;
                        rxIndex = 0;
                    }
                    else if(c == 'W'){
                        ppg_state = STATE_READ_WINDOW; 
                        winSampleCount = 0;
                        rxIndex = 0;
                    }
                break;

                case STATE_READ_LINE:
                    if(c == '\n'){
                        rxBuffer[rxIndex] = 0; 
                        // ... (Your sscanf logic remains here) ...
                        // If logic is heavy, consider yielding here too
                         unsigned long long pw, ph, rr_int, ps_t, pm_t, pe_t;
                        int items = sscanf(rxBuffer, "%llu, %llu, %llu, %llu, %llu, %llu", 
                                           &pw, &ph, &rr_int, &ps_t, &pm_t, &pe_t);
                        if(items == 6){
                            ppg_features.pw = pw; ppg_features.ph = ph;
                            ppg_features.rr_interval = rr_int; ppg_features.ps_t = ps_t;
                            ppg_features.pm_t = pm_t; ppg_features.pe_t = pe_t;
                            xQueueSend(xPPGQueue, &ppg_features, 0);
                            ppg_state = STATE_SEARCH_HEADER;
                        }
                        rxIndex = 0;
                    } else {
                        if(rxIndex < 99 && (c != 'F')) rxBuffer[rxIndex++] = c;
                        else if(rxIndex >= 99) ppg_state = STATE_SEARCH_HEADER;
                    }
                break;
                
                case STATE_READ_WINDOW:
                    if(c == '\n'){
                        rxBuffer[rxIndex] = 0; 
                        if (winSampleCount < PPG_WIN_LEN) {
                            ppg_window_buffer[winSampleCount] = atof(rxBuffer);
                            winSampleCount++;
                        }
                        rxIndex = 0; 
                        if (winSampleCount >= PPG_WIN_LEN) {
                            ppg_window_ready = true; 
                            xQueueSend(xPPGMLQueue, &ppg_window_buffer, 0); 
                            ppg_state = STATE_SEARCH_HEADER;
                        }
                    } 
                    else {
                        if ((c >= '0' && c <= '9') || c == '.' || c == '-') {
                            if (rxIndex < 30) rxBuffer[rxIndex++] = c;
                        }
                    }
                break;
            }
        }
        
        // --- CRITICAL: Yield immediately ---
        // If we ran out of budget, yield to let ECG run. 
        // If buffer was empty, wait 5ms.
        if (ppgUart.available() > 0) {
            vTaskDelay(1); // Minimal yield (1 tick) to switch context back to ECG
        } else {
            vTaskDelay(pdMS_TO_TICKS(5)); // Buffer empty, sleep longer
        }
    }
}

// void connections(void* param){
// 	uint32_t schedule_counter = 0;
	
	
// 	for(;;){

// 		while(xQueueReceive(xECGMLQueue, &ml_ecg_buf, 100) == pdTRUE){
// 			// Memcpy the buffer
// 			Serial.printf("Received ECG ML Data in main code\n");
// 			ecg_transmit = true;
// 		}

// 		while(xQueueReceive(xPPGMLQueue, &ml_ppg_buf, 100) == pdTRUE){
// 			// Memcpy the buffer
// 			Serial.printf("Received PPG ML Data in main code\n");
// 			ppg_transmit = true;
			
// 		}

// 		while(xQueueReceive(xFeatureQueue, &feature_buf[feature_idx], 0) == pdTRUE){
            
//             // 1. Wait safely for matching PPG (1 second timeout)
//             if(xQueueReceive(xPPGQueue, &ppg_features, pdMS_TO_TICKS(1000)) == pdTRUE){ 
                
//                 // --- SUCCESS: Both packets arrived ---
//                 Serial.printf("Matched PPG! Calculating features.\n");
                
//                 // Calculate PTT
//                 // Note: Using feature_buf[feature_idx] because we haven't incremented yet
//                 long long diff = (long long)ppg_features.pm_t - (long long)feature_buf[feature_idx].rp_time;

// 				if (diff > 0 && diff < 2000) {
// 					// Valid PTT
// 					feature_buf[feature_idx].ptt = (int)diff; // Safe to cast to int now
// 					Serial.printf("PTT: %lld ms\n", diff);
// 				} else {
// 					// Invalid (Negative or Huge)
// 					feature_buf[feature_idx].ptt = 0;
// 					Serial.printf("Invalid PTT Diff: %lld ms\n", diff);
// 				}
//                 // Store valid data
// 				Serial.printf("Received ppg features, transmitting...\n");
// 				Serial.printf("All received features:\n");
// 				Serial.printf("ECG BPM: %d\n", feature_buf[feature_idx].heart_rate);
// 				Serial.printf("HRV: %f\n", feature_buf[feature_idx].hrv);
// 				Serial.printf("R Peak Time: %llu\n", feature_buf[feature_idx].rp_time);
// 				Serial.printf("PPG PW: %llu\n", ppg_features.pw);
// 				Serial.printf("PPG PH: %llu\n", ppg_features.ph);
// 				Serial.printf("PPG RR Interval: %llu\n", ppg_features.rr_interval);
// 				Serial.printf("PPG PS Time: %llu\n", ppg_features.ps_t);
// 				Serial.printf("PPG PM Time: %llu\n", ppg_features.pm_t);
// 				Serial.printf("PPG PE Time: %llu\n", ppg_features.pe_t);

//                 // Debug Prints
				


//             } else {
//                 // --- FAILURE: ECG arrived, but PPG timed out ---
//                 //Serial.println("Warning: PPG missing. Marking packet incomplete.");
                
//                 // IMPORTANT: Zero out the missing fields so you don't send garbage!
//                 feature_buf[feature_idx].ptt = 0;
//             }

//             // 2. Increment Buffer Index
//             feature_idx = (feature_idx + 1) % 5; 
//         }

// 		if(ecg_transmit && ppg_transmit){
// 			// Ready to send ML data
// 			oneshotML = false;
// 			Serial.printf("------- Forming JSON/Sending Serial -------\n");
// 			ecg_transmit = false;
// 			ppg_transmit = false;
// 			sendML();

// 		}

// 		vTaskDelay(pdMS_TO_TICKS(200));
// 	}
// }

void loop() { /* NOTHING HERE, RTOS SCHEDULER HANDLES */}

void sendML(){
	
	
}

void sendFeatures(){
	// Send just ECG for now
	// Form the JSON!
	JsonDocument feature_json;
	int index_to_send = (feature_idx - 1 + 5) % 5;
	feature_json["timestamp"] = 0;
	feature_json["heart_rate"] = feature_buf[index_to_send].heart_rate;
	feature_json["hrv"] = feature_buf[index_to_send].hrv;
	feature_json["ptt"] = feature_buf[index_to_send].rp_time - ppg_features.pm_t; // Testing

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
	https.begin(client, feature_endpoint);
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





