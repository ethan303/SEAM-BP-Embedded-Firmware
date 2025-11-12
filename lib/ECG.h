#ifndef ECG_H
#define ECG_H

#include <Arduino.h>
#include "protocentral_ads1293.h"
//#include <Wire.h>


#define SENDSERIAL 0
#define SERIAL_LENGTH 18
#define DRDY_PIN 6
#define CSB_PIN 5
#define SCK_PIN 36
#define MOSI_PIN 35
#define MISO_PIN 37
#define TEST_LED 11
#define ECG_LEN 15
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
    void detectRPeak(); // detect R-peaks in the filtered signal

    bool getSample(int32_t&);
    void sendSerialECG(uint32_t, int32_t, int32_t, int32_t);
    

    
// ---------- Pins ----------
    uint8_t _drdyPin; // Data Ready pin

// ---------- Sampling / timing ----------

    volatile uint32_t numSamp = 0;
    const uint16_t fs = 200; // Sampling frequency in Hz
    const uint16_t fsInterval = 1000 / fs; // Sampling interval in ms
    const uint16_t numCoefficients = 73; // Number of FIR filter coefficients
    static const uint16_t NA = 3; 
    // Fifo variables
    
    volatile int8_t fifo_head;
    volatile int8_t fifo_tail;
    volatile uint32_t fifo_size;
    uint64_t timestamp = 0;
    uint8_t msg[SERIAL_LENGTH];

// ---------- Raw / filtered signals ----------
  
  float history[73]; // History buffer for FIR filter
  float filteredSample[NA]; // Latest filtered ECG sample
  int32_t filtDerivative[NA]; // Derivative of filtered signal for peak detection


// ---------- Baseline ----------
  float baseline; // Baseline value
  float sumBaseline = 0; // Sum for moving average
  const uint16_t baselineWindow = 256; // Window size for moving average
  uint16_t baselineCount = 0; // Count of samples for moving average


// ---------- FIR Filter Coefficients ----------
const float B_ECG[73] = {
  -0.0001556846692,-0.000290942553,-0.0001241198916,0.0005774537567, 0.001497221529,
   0.001751439413,0.0006636329927,-0.001228401321,-0.002176283859,-0.0007842805935,
   0.002128340304, 0.003616601694, 0.001369902748,-0.003246544162,-0.005542346276,
  -0.002034057165, 0.004958195146, 0.008233439177, 0.002800857415,-0.007500819396,
   -0.01194308605,-0.003609455191,  0.01133445371,  0.01717301086, 0.004401540849,
    -0.0173417069, -0.02501172759,-0.005109355319,  0.02766740695,  0.03846516088,
   0.005669405218, -0.04954809695, -0.06972316653,-0.006029745564,   0.1336907148,
     0.2781867981,   0.3394872844,   0.2781867981,   0.1336907148,-0.006029745564,
   -0.06972316653, -0.04954809695, 0.005669405218,  0.03846516088,  0.02766740695,
  -0.005109355319, -0.02501172759,  -0.0173417069, 0.004401540849,  0.01717301086,
    0.01133445371,-0.003609455191, -0.01194308605,-0.007500819396, 0.002800857415,
   0.008233439177, 0.004958195146,-0.002034057165,-0.005542346276,-0.003246544162,
   0.001369902748, 0.003616601694, 0.002128340304,-0.0007842805935,-0.002176283859,
  -0.001228401321,0.0006636329927, 0.001751439413, 0.001497221529,0.0005774537567,
  -0.0001241198916,-0.000290942553,-0.0001556846692
};

// --------- Window ----------
static const uint16_t WINDOW_SIZE = 250; // Size of the sliding window
static const uint16_t PRE_PEAK = 125; // Samples before the peak
static const uint16_t POST_PEAK = 124; // Samples after the peak

float windowBuffer[WINDOW_SIZE]; // Circular buffer for the sliding window
uint16_t windowIndex = 0; // Current index in the circular buffer
bool windowSend = false; // Flag to indicate if window is ready to send
float peakWindow[WINDOW_SIZE]; // Output window around detected peak
volatile bool capturingWindow = false; // Flag to pause writes during window capture

// ---------- R-peak detection ----------
enum ProcStateECG { INIT_ECG, 
    SEARCH_PEAK_ECG, 
    PEAK_CANDIDATE_ECG } procState;

    int32_t candidatePulseWidth;
    float currentMaxDiff;       // current most negative derivative
    uint32_t indMaxDiff;        // index of current most negative derivative
    uint32_t lastindMaxDiff;    // index of last most negative derivative
    uint16_t RRinterval;       // latest RR interval in ms
    bool heartbeat;
    const float ECG_DER_THRESHOLD = -900;
};
#endif