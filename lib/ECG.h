#ifndef ECG_H
#define ECG_H

#include <Arduino.h>
#include "pt_bpf_200hz.h"
#include "ecg_lpf_400hz.h"
#include "ArduinoJson.h"
#include "Sparkfun_ADS1219.h"

#define SERIAL_LENGTH 22
#define DRDY_PIN 6
#define CSB_PIN 5
#define SCK_PIN 36
#define MOSI_PIN 35
#define MISO_PIN 37
#define TEST_LED 11
#define ECG_LEN 15
#define HRV_WIN 20

#define FS 400 // CHANGE HERE
#define TS 1/FS
#define FS_PT 200
#define TS_PT 5

// PT Algorithm preprocessor defines (ALL @ 267 Hz)
#define INIT_SAMPLES FS_PT*2 // # of learning phase samples @ 267 Hz
#define DERIVATIVE_HISTORY 5
#define MWI_WINDOW_SIZE 30
#define BPF_SIZE 76 // may change
#define SQUARED_SIZE 74
#define INITIAL_AVG FS_PT // Init to 60bpm to begin with
#define RR_BUF_SIZE 8
#define MIN_RR_SAMPLES 200/TS_PT // minimum amount of samples before searching again (200ms @ 267 Hz)
#define SOFT_RR_SAMPLES 360/TS_PT // If RR interval detected is <= 360ms, could be a T-wave. this tracks # samples for that

#define ML_WINDOW_SIZE 1250

class ECG {
public:

struct ecg_features {
  int32_t heart_rate;
  float rr_interval;
  uint64_t r_peak_time;
  int32_t r_peak_amplitude;
  int32_t bl_amplitude;
  int32_t j_point_amplitude;
  float hrv;
};

struct ecg_feature_packet {
  int32_t heart_rate;
  float hrv;
  int32_t ptt; // Put dummy value in for PTT now
  uint64_t rp_time;
};


    ECG(); // constructor with DRDY pin
    
    void begin(); // initialize the ECG module
    void update(); // update the ECG data
    float getFilteredSample(); // get the latest filtered ECG sample
    uint16_t getRRInterval(); // get the latest RR interval
    bool RpeakDetected(); // Flag if a new R-peak is detected
    bool getPeakWindow(float* buffer); // Copy the peak window to provided buffer
    uint32_t rawSample; // Latest raw ECG sample


    // FIFO Variables & Functions
    volatile uint32_t fifo_size = 0;
    uint16_t ecg_fifo[ECG_LEN];
    volatile int32_t fifo_head = 0;
    volatile int32_t fifo_tail = 0;
    void pushSample(uint32_t);
    bool getSample(uint32_t&);

    bool feature_ready = false; // Signals to main code task to send data struct to RTOS queue
    struct ecg_features ECG_Features;
    struct ecg_feature_packet ECG_feature_packet;

    uint64_t timestamp = 0;
    float fractional_ms = 0;

    bool led_state_ecg = false;

    

    bool ml_send = false;

     int32_t ml_sample;

private:
    void baselineUpdate(); // update the baseline using a moving average filter
    void firFilter(); // apply FIR filter to the raw sample


    // Pan-Tompkins algorithm functions
    float panTompkinsDerivative(); // 5-point derivative filter
    void ptFiltering();
    void sendSerialECG(uint32_t, int32_t, int32_t, int32_t, int32_t);
    void detectRPeak(); // detect R-peaks using Pan-Tompkins algorithm
    void extractFeatures(uint32_t, int);
    void updateHRV(int32_t rr); // input is rr in ms

    // Interpolation and sending to ML
    bool splineInterpolator(float);

    // Debug features function (dumps full windwo with extracted features marked)
    void printDebugFeatures(int32_t, int32_t, int32_t, int32_t);

    SfeADS1219ArdI2C ads1219;

// ---------- Pins ----------
    uint8_t _drdyPin; // Data Ready pin

// ---------- Sampling / timing ----------

    volatile uint32_t nsamp = 0;
    uint32_t nsamp_pt = 0;
    const uint16_t fs = FS; // Sampling frequency in Hz
    const uint16_t fsInterval = 1000 / fs; // Sampling interval in ms
    const uint16_t numCoefficients_BPF = 76; // Number of FIR filter coefficients
 
    // Fifo variables
    volatile int8_t fifo_head;
    volatile int8_t fifo_tail;
    volatile uint32_t fifo_size;
    
    uint8_t msg[SERIAL_LENGTH];

// ---------- Raw / filtered signals ----------
  float raw_buf[BPF_SIZE]; // History buffer for FIR filter
  float ecg_lpf_buf[ML_L];
  int32_t mlWindow[500]; // 5 second window -> use this (find latencies) for capturePeakWindow
  uint32_t ml_index = 0;
  int32_t finalMLBuffer[1250];
  uint32_t wait_samples = 50; // Wait for enough samples to arrive

 


// ---------- Baseline ----------
  float baseline; // Baseline value
  float sumBaseline = 0; // Sum for moving average
  const uint16_t baselineWindow = 256; // Window size for moving average
  uint16_t baselineCount = 0; // Count of samples for moving average


// --------- Window ----------
static const uint16_t WINDOW_SIZE = 500; // Size of the sliding window
static const uint16_t PRE_PEAK = 125; // Samples before the peak
static const uint16_t POST_PEAK = 124; // Samples after the peak

float windowBuffer[WINDOW_SIZE]; // Circular buffer for the sliding window
uint16_t windowIndex = 0; // Current index in the circular buffer
bool windowSend = false; // Flag to indicate if window is ready to send
float peakWindow[WINDOW_SIZE]; // Output window around detected peak
volatile bool capturingWindow = false; // Flag to pause writes during window capture
int32_t windowPT[WINDOW_SIZE];
uint32_t PTIndex = 0;


// For HRV:
int32_t hrv_buf[HRV_WIN]; // Keep larger history here
uint32_t hrv_idx = 0;
uint8_t hrv_count = 0;


// ---------- Pan-Tompkins QRS Detection ----------
// Pan-Tompkins algorithm buffers & variables
enum peak_detect_state {INIT, LEARNING_P1, SEARCH_PEAK, PEAK_TRACKING, REFRACTORY, SEARCH_BACK};
enum peak_detect_state peak_state;
int32_t ecg_bpf_buf[BPF_SIZE];              // Bandpass filtered signal buffer (current + 2 previous)
int32_t pt_input_buf[BPF_SIZE]; // For input of raw 200Hz
float deriv_buf[DERIVATIVE_HISTORY];  // Derivative filter history buffer
float curr_deriv;

float ecg_sq_buf[SQUARED_SIZE];
uint32_t squaredIndex = 0;

float mwi_buf[MWI_WINDOW_SIZE]; // Moving window integration buffer
uint16_t mwi_index = 0;       // Index for circular MWI buffer
float mwi_sum = 0;            // Sum for MWI (for efficiency)
int32_t curr_integrated;

int refined_peak_index; // Index of peak relative to nsamp_pt
int ml_peak_index;

int32_t marked;

// Pan-Tompkins state variables
bool heartbeat = false;
bool i_detected = false;

// Adaptive thresholds
float signal_peak = 0;
float noise_peak = 0;
float threshold_i1 = 0;
float threshold_i2 = 0;
float threshold_f1 = 0;
float threshold_f2 = 0;
float max_int = 0;
float max_bpf = 0;
float spki = 0;
float npki = 0;
float spkf = 0;
float npkf = 0;
int wait_counter = 0;
bool refrac_period = false;
int num_rr = 0;


// Peak detection
bool peak_found = false;
uint32_t peak_index = 0;
float peak_value = 0;
float prev_integrated = 0;  // Track previous integrated value to detect peak completion
uint32_t last_rr_index = 0;
float missed_peak_value = 0;
int missed_peak_index = 0;
float prev_slope = 0; // Slope tracking for T wave supression in SOFT refractory

int32_t sum_pt = 0;
uint16_t pt_count = 0;
int32_t pt_sample;

JsonDocument feature_doc;
JsonDocument ml_data;



// RR interval history
float rr_intervals_recent[8];
float rr_intervals_nom[8];
uint8_t rr_index = 0;
uint8_t rr_count_nom = 0;
uint8_t rr_count_recent = 0;
float avg_rr_nom = INITIAL_AVG;
float avg_rr_recent = INITIAL_AVG;

int missed_counter = 0;


};
#endif