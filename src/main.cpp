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
	Serial.println("Starting synchronization with PPG controller\n");

	wifiInit();
	if(WiFi.status() == WL_CONNECTED){
		timeSync();
	}

	// --- STEP 1: Handshake ---
    bool synced = false;
    char rec = 0;
	Serial.printf("Sending r command for synchronization...\n");
    
    while (!synced) {
        
        // 1. Send Request
        ppgUart.print('r'); 
        
        // 2. Listen for Ack ('a')
        // Wait up to 100ms for response
        unsigned long start_wait = millis();
        while(millis() - start_wait < 100) {
            if (ppgUart.available()) {
				Serial.printf("Reading a command for synchronization\n");
                rec = ppgUart.read();
                if (rec == 'a') {
                    synced = true;
                    break;
                }
            }
        }
    }

	if(!synced) {
		Serial.println("Error: PPG Sync Failed!");
	} else {
		Serial.println("PPG Sync Successful!");
		while(ppgUart.available()) ppgUart.read(); // Drain buffer
        // Send time with newline terminator
		time_t now;
		time(&now);
		current_time = (uint64_t)now * 1000; 

		// Send the FRESH time
		ppgUart.printf("%llu\n", current_time); 
		Serial.printf("Sent Timestamp: %llu\n", current_time);
		
		// Set ECG to the FRESH time
		myECG.timestamp = current_time;
	}
	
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
	xTaskCreate(connections, "ConnectionTask", 16000, NULL, 5,  &connTask_h); // Go ahead and start connecting/syncing
	xTaskCreate(process, "ProcessingTask", 10240, NULL, 5, &procTask_h);
	xTaskCreate(ecgAcquire, "ECGAcquireTask", 4000, NULL, 20, &ecgAcqTask_h);
	xTaskCreate(ppgAcquire, "PPGAcquireTask", 12000, NULL, 5, &ppgAcqTask_h);
	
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
				//Serial.printf("Read feature ready, sending to connection task...\n");
				xQueueSend(xFeatureQueue, &(myECG.ECG_feature_packet), 0);
			}

			if(myECG.ml_send){
				myECG.ml_send = false;
				xQueueSend(xECGMLQueue, &ml_ecg_buf, 0);
			}

		vTaskDelay(pdMS_TO_TICKS(20)); // 20 ms poll
		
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

void ppgAcquire(void* param){
    enum ParseState {
        STATE_SEARCH_HEADER,
        STATE_READ_LINE,
        STATE_READ_WINDOW
    };
    enum ParseState ppg_state = STATE_SEARCH_HEADER;
    
    char rxBuffer[100]; 
    int rxIndex = 0;
    int winSampleCount = 0; // Track how many window samples we've received

    for(;;){
        // Drain UART Buffer
        while(ppgUart.available() > 0){
            char c = ppgUart.read();

            // Check if this is a battery update (Outside state machine for safety)
            if(c == 'B'){
                bat_lvl = ppgUart.parseFloat();
                Serial.printf("Received battery update: %.2f\n", bat_lvl);
                continue; // Skip state machine for this char
            }

            switch(ppg_state){
                // --- 1. SEARCH FOR HEADER ---
                case STATE_SEARCH_HEADER:
                    if(c == 'F'){
                        ppg_state = STATE_READ_LINE; // Go to Feature Mode
                        rxIndex = 0;
                    }
                    else if(c == 'W'){
                        ppg_state = STATE_READ_WINDOW; // Go to Window Mode
                        winSampleCount = 0;
                        rxIndex = 0;
                        // Serial.println("Rx: Start Window");
                    }
                break;

                // --- 2. READ FEATURE LINE ('F') ---
                case STATE_READ_LINE:
                    if(c == '\n'){
                        rxBuffer[rxIndex] = 0; 
                        
                        unsigned long long pw, ph, rr_int, ps_t, pm_t, pe_t;
                        int items = sscanf(rxBuffer, "%llu, %llu, %llu, %llu, %llu, %llu", 
                                           &pw, &ph, &rr_int, &ps_t, &pm_t, &pe_t);

                        if(items == 6){
                            Serial.printf("Parsed Features: %llu | %llu\n", pw, ps_t);
                            
                            ppg_features.pw = pw;
                            ppg_features.ph = ph;
                            ppg_features.rr_interval = rr_int;
                            ppg_features.ps_t = ps_t;
                            ppg_features.pm_t = pm_t;
                            ppg_features.pe_t = pe_t;

                            xQueueSend(xPPGQueue, &ppg_features, 0);
                            ppg_state = STATE_SEARCH_HEADER;
                        }
                    } else {
                        if(rxIndex < 99 && (c != 'F')) rxBuffer[rxIndex++] = c;
                        else if(rxIndex >= 99) ppg_state = STATE_SEARCH_HEADER; // Overflow protection
                    }
                break;
                
                // --- 3. READ WINDOW DATA ('W') ---
                case STATE_READ_WINDOW:
                    if(c == '\n'){
                        rxBuffer[rxIndex] = 0; // Terminate string
                        
                        // Parse float (much faster than sscanf for single value)
                        if (winSampleCount < PPG_WIN_LEN) {
                            ppg_window_buffer[winSampleCount] = atof(rxBuffer);
                            winSampleCount++;
                        }

                        rxIndex = 0; // Reset for next line

                        // Check if we are done
                        if (winSampleCount >= PPG_WIN_LEN) {
                            Serial.printf("Rx: Window Complete (%d samples)\n", winSampleCount);
                            ppg_window_ready = true; // Signal main task if needed
                            
                            // Send pointer to buffer base address
                            xQueueSend(xPPGMLQueue, &ppg_window_buffer, 0); 
                            
                            ppg_state = STATE_SEARCH_HEADER;
                        }
                    } 
                    else {
                        // Only buffer valid number characters to be safe
                        if ((c >= '0' && c <= '9') || c == '.' || c == '-') {
                            if (rxIndex < 30) rxBuffer[rxIndex++] = c;
                        }
                    }
                break;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20)); // Check frequently (5ms) to empty FIFO
    }
}

void connections(void* param){
	uint32_t schedule_counter = 0;
	
	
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

		while(xQueueReceive(xECGMLQueue, &ml_ecg_buf, 100) == pdTRUE){
			// Memcpy the buffer
			Serial.printf("Received ECG ML Data in main code\n");
			ecg_transmit = true;
		}

		while(xQueueReceive(xPPGMLQueue, &ml_ppg_buf, 100) == pdTRUE){
			// Memcpy the buffer
			Serial.printf("Received PPG ML Data in main code\n");
			ppg_transmit = true;
			
		}

		while(xQueueReceive(xFeatureQueue, &feature_buf[feature_idx], 0) == pdTRUE){
            
            // 1. Wait safely for matching PPG (1 second timeout)
            if(xQueueReceive(xPPGQueue, &ppg_features, pdMS_TO_TICKS(1000)) == pdTRUE){ 
                
                // --- SUCCESS: Both packets arrived ---
                Serial.printf("Matched PPG! Calculating features.\n");
                
                // Calculate PTT
                // Note: Using feature_buf[feature_idx] because we haven't incremented yet
                long long diff = (long long)ppg_features.pm_t - (long long)feature_buf[feature_idx].rp_time;

				if (diff > 0 && diff < 2000) {
					// Valid PTT
					feature_buf[feature_idx].ptt = (int)diff; // Safe to cast to int now
					Serial.printf("PTT: %lld ms\n", diff);
				} else {
					// Invalid (Negative or Huge)
					feature_buf[feature_idx].ptt = 0;
					Serial.printf("Invalid PTT Diff: %lld ms\n", diff);
				}
                // Store valid data
				Serial.printf("Received ppg features, transmitting...\n");
				Serial.printf("All received features:\n");
				Serial.printf("ECG BPM: %d\n", feature_buf[feature_idx].heart_rate);
				Serial.printf("HRV: %f\n", feature_buf[feature_idx].hrv);
				Serial.printf("R Peak Time: %llu\n", feature_buf[feature_idx].rp_time);
				Serial.printf("PPG PW: %llu\n", ppg_features.pw);
				Serial.printf("PPG PH: %llu\n", ppg_features.ph);
				Serial.printf("PPG RR Interval: %llu\n", ppg_features.rr_interval);
				Serial.printf("PPG PS Time: %llu\n", ppg_features.ps_t);
				Serial.printf("PPG PM Time: %llu\n", ppg_features.pm_t);
				Serial.printf("PPG PE Time: %llu\n", ppg_features.pe_t);

                // Debug Prints
				


            } else {
                // --- FAILURE: ECG arrived, but PPG timed out ---
                //Serial.println("Warning: PPG missing. Marking packet incomplete.");
                
                // IMPORTANT: Zero out the missing fields so you don't send garbage!
                feature_buf[feature_idx].ptt = 0;
            }

            // 2. Increment Buffer Index
            feature_idx = (feature_idx + 1) % 5; 
        }

		if(ecg_transmit && ppg_transmit && oneshotML){
			// Ready to send ML data
			oneshotML = false;
			Serial.printf("------- Sending to ML endpoint -------\n");
			ecg_transmit = false;
			ppg_transmit = false;
			sendML();

		}

		vTaskDelay(pdMS_TO_TICKS(200));
	}
}

void loop() { /* NOTHING HERE, RTOS SCHEDULER HANDLES */}

void sendML(){
	// Form the JSON!
	// 1. Allocate HUGE Buffer (48KB). 
    // JSON overhead is high (brackets, commas, keys). 
    // 2500 samples * ~15 bytes/sample = ~37KB. We allocate 48KB for safety.
	if(ESP.getFreeHeap() < 60000) {
        Serial.println("Low memory! Skipping ML send to prevent crash.");
        return;
    }
    DynamicJsonDocument doc(49152); 

    // Check if allocation succeeded
    if (doc.capacity() == 0) {
        Serial.println("[Error] Heap allocation failed! Window dropped.");
        return;
    }


    // Add ECG Array
    JsonArray ecgArray = doc.createNestedArray("ecg");
    for (int i = 0; i < ML_WINDOW_SIZE; i++) {
        ecgArray.add(ml_ecg_buf[i]);
    }

    // Add PPG Array
    JsonArray ppgArray = doc.createNestedArray("ppg");
    for (int i = 0; i < ML_WINDOW_SIZE; i++) {
        // Truncate PPG to 2 decimal places to save ~5KB of bandwidth
        // e.g. 123.45678 -> 123.45
        ppgArray.add((int)(ppg_window_buffer[i] * 100) / 100.0);
    }

    // 4. Serialize to String
    // Note: We need a massive string buffer. 
    // Using 'measureJson' lets us allocate exactly what we need.
    String body;
    // Pre-allocate to prevent heap fragmentation during serialization
    body.reserve(measureJson(doc) + 100); 
    serializeJson(doc, body);
	Serial.println(body);

    Serial.printf("[TX] Payload Size: %d bytes. Sending...\n", body.length());
	
	WiFiClientSecure client;
	client.setCACert(MLrootCACertificate);
	client.setTimeout(15000);
	client.setInsecure();
	client.setHandshakeTimeout(30);

	HTTPClient https;
	https.begin(client, ml_endpoint);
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





