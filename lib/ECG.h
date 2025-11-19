#ifndef ECG_H
#define ECG_H

#include <Arduino.h>
#include "protocentral_ads1293.h"
//#include <Wire.h>


#define SERIAL_LENGTH 18
#define DRDY_PIN 6
#define CSB_PIN 5
#define SCK_PIN 36
#define MOSI_PIN 35
#define MISO_PIN 37
#define TEST_LED 11
#define ECG_LEN 15

// PT Algorithm preprocessor defines (ALL @ 267 Hz)
#define INIT_SAMPLES 500  // # of learning phase samples @ 267 Hz
#define DERIVATIVE_HISTORY 5
#define MWI_WINDOW_SIZE 30
#define BPF_SIZE 74 // may change
#define SQUARED_SIZE 74
#define INITIAL_AVG 267 // Init to 60bpm to begin with
#define RR_BUF_SIZE 8
#define MIN_RR_SAMPLES 53 // minimum amount of samples before searching again (200ms @ 267 Hz)
#define SOFT_RR_SAMPLES 96 // If RR interval detected is <= 360ms, could be a T-wave. this tracks # samples for that

class ECG {
public:

    ECG(); // constructor with DRDY pin
    
    void begin(); // initialize the ECG module
    void update(); // update the ECG data
    float getFilteredSample(); // get the latest filtered ECG sample
    uint16_t getRRInterval(); // get the latest RR interval
    bool RpeakDetected(); // Flag if a new R-peak is detected
    bool getPeakWindow(float* buffer); // Copy the peak window to provided buffer
    void capturePeakWindow();
    int32_t rawSample; // Latest raw ECG sample

    // Driver Object
    ads1293* ecg;
    volatile int32_t ecg_fifo[ECG_LEN]; // Make this public for interrupt access
    void pushSample(int32_t);

private:
    void baselineUpdate(); // update the baseline using a moving average filter
    void firFilter(); // apply FIR filter to the raw sample
    void detectRPeak(); // detect R-peaks using Pan-Tompkins algorithm

    // Pan-Tompkins algorithm functions
    float panTompkinsDerivative(); // 5-point derivative filter

    bool getSample(int32_t&);
    void sendSerialECG(uint32_t, int32_t, int32_t, int32_t);
    

    
// ---------- Pins ----------
    uint8_t _drdyPin; // Data Ready pin

// ---------- Sampling / timing ----------

    volatile uint32_t nsamp = 0;
    const uint16_t fs = 267; // Sampling frequency in Hz
    const uint16_t fsInterval = 1000 / fs; // Sampling interval in ms
    const uint16_t numCoefficients_BPF = 74; // Number of FIR filter coefficients
 
    // Fifo variables
    volatile int8_t fifo_head;
    volatile int8_t fifo_tail;
    volatile uint32_t fifo_size;
    float timestamp = 0;
    uint8_t msg[SERIAL_LENGTH];

// ---------- Raw / filtered signals ----------
  float raw_buf[74]; // History buffer for FIR filter
 


// ---------- Baseline ----------
  float baseline; // Baseline value
  float sumBaseline = 0; // Sum for moving average
  const uint16_t baselineWindow = 256; // Window size for moving average
  uint16_t baselineCount = 0; // Count of samples for moving average


// ---------- FIR Filter Coefficients ----------
const float BPF_ECG[74] = {
  -0.0003567949752,-0.0005288565299,-0.000675402116,-0.000541493122, 9.09736118e-05,
   0.001393750077, 0.003404864809, 0.005954221822, 0.008633570746,  0.01083968021,
    0.01189745218,  0.01124427933, 0.008631135337, 0.004276438616,-0.001091949875,
  -0.006347114686, -0.01022599638, -0.01169501711, -0.01032300014, -0.00654353248,
  -0.001701434725, 0.002175115747, 0.002860985463,-0.001419628388, -0.01135098282,
   -0.02607672662, -0.04310571402, -0.05865529552, -0.06840131432, -0.06848619878,
   -0.05654770881, -0.03250018507, 0.001158144325,  0.03963209316,  0.07668437064,
     0.1058839485,    0.121963568,    0.121963568,   0.1058839485,  0.07668437064,
    0.03963209316, 0.001158144325, -0.03250018507, -0.05654770881, -0.06848619878,
   -0.06840131432, -0.05865529552, -0.04310571402, -0.02607672662, -0.01135098282,
  -0.001419628388, 0.002860985463, 0.002175115747,-0.001701434725, -0.00654353248,
   -0.01032300014, -0.01169501711, -0.01022599638,-0.006347114686,-0.001091949875,
   0.004276438616, 0.008631135337,  0.01124427933,  0.01189745218,  0.01083968021,
   0.008633570746, 0.005954221822, 0.003404864809, 0.001393750077, 9.09736118e-05,
  -0.000541493122,-0.000675402116,-0.0005288565299,-0.0003567949752
};


// --------- Window ----------
static const uint16_t WINDOW_SIZE = 267; // Size of the sliding window
static const uint16_t PRE_PEAK = 125; // Samples before the peak
static const uint16_t POST_PEAK = 124; // Samples after the peak

float windowBuffer[WINDOW_SIZE]; // Circular buffer for the sliding window
uint16_t windowIndex = 0; // Current index in the circular buffer
bool windowSend = false; // Flag to indicate if window is ready to send
float peakWindow[WINDOW_SIZE]; // Output window around detected peak
volatile bool capturingWindow = false; // Flag to pause writes during window capture

// ---------- Pan-Tompkins QRS Detection ----------
// Pan-Tompkins algorithm buffers & variables
enum peak_detect_state {LEARNING_P1, SEARCH_PEAK, PEAK_TRACKING, REFRACTORY, SEARCH_BACK};
enum peak_detect_state peak_state;
int32_t ecg_bpf_buf[BPF_SIZE];              // Bandpass filtered signal buffer (current + 2 previous)
float deriv_buf[DERIVATIVE_HISTORY];  // Derivative filter history buffer
float curr_deriv;

float ecg_sq_buf[SQUARED_SIZE];

float mwi_buf[MWI_WINDOW_SIZE]; // Moving window integration buffer
uint16_t mwi_index = 0;       // Index for circular MWI buffer
float mwi_sum = 0;            // Sum for MWI (for efficiency)
int32_t curr_integrated;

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

// RR interval history
float rr_intervals_recent[8];
float rr_intervals_nom[8];
uint8_t rr_index = 0;
uint8_t rr_count_nom = 0;
uint8_t rr_count_recent = 0;
float avg_rr_nom = INITIAL_AVG;
float avg_rr_recent = INITIAL_AVG;

struct ecg_features {
  float rr_interval;
  uint32_t r_peak_time;
  uint32_t r_peak_amplitude;
  uint32_t bl_amplitude;
  uint32_t j_point_amplitude;
};
struct ecg_features ECG_Features;
};
#endif