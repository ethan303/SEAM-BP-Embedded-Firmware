#include <Arduino.h>
#include "MAX86174A/MAX86174A.h"

#define SERIAL_LENGTH 10
#ifndef PPG_H
#define PPG_H

class PPG {
public:

    PPG(); // constructor
    
    void begin(); // initialize the PPG module
    void update(); // update the PPG data
    float getFilteredSample(); // get the latest filtered PPG sample
    uint16_t getInterval(); // get the latest interval
    bool peakDetected(); // Flag if a new peak is detected
    bool getPeakWindow(float* buffer); // Copy the peak window to provided buffer
    void capturePeakWindow();
    
    // Driver wrappers
    uint16_t checkSamples();
    bool empty();
    void readSample();

private:

    void baselineUpdate(); // update the baseline using a moving average filter
    void firFilter(); // apply FIR filter to the raw sample
    void detectPeak(); // detect peaks in the filtered signal
    void sendSerial(uint32_t timestamp, int32_t ppg1);
    uint8_t msg[10];
        

// ---------- Driver Object ----------
    MAX86174* ppg_sensor;

    
// ---------- Pins ----------
    uint8_t _drdyPin; // Data Ready pin

// ---------- Sampling / timing ----------
   volatile uint32_t numSamp = 0;
   const uint16_t fs = 250; // Sampling frequency in Hz
   const uint16_t fsInterval = 1000 / fs; // Sampling interval in ms
   const uint16_t numCoefficients = 28; // Number of FIR filter coefficients
   static const uint16_t NA = 3; 

// ---------- Raw / filtered signals ----------
  ppg_sample raw_sample;
  uint32_t sample_timestamp = 0;
  float history[28]; // History buffer for FIR filter
  float filteredSample[NA]; // Latest filtered PPG sample
  float filtDerivative[NA]; // Derivative of filtered signal for peak detection


// ---------- Baseline ----------
  float baseline; // Baseline value
  float sumBaseline = 0; // Sum for moving average
  const uint16_t baselineWindow = 128; // Window size for moving average
  uint16_t baselineCount = 0; // Count of samples for moving average


// ---------- FIR Filter Coefficients ----------
 float B[28] = {
      -0.00261593750983302, -0.00342004177861320, -0.00481534265185782, -0.00617856476600032, -0.00621084161135931,
      -0.00319269831326030,	0.00454784674657403, 0.0180761698843438, 0.0373655176619654, 0.0610435096770269,
       0.0864733630698441,	0.110181806200840,	0.128546032239392,	0.138573309357445,	0.138573309357445,
       	0.128546032239392,	0.110181806200840,	0.0864733630698441,	0.0610435096770269,	0.0373655176619654,
        0.0180761698843438,	0.00454784674657403, -0.00319269831326030,	-0.00621084161135931,
        -0.00617856476600032, -0.00481534265185782, -0.00342004177861320, -0.00261593750983302
    };  // determined using MATLAB DSP Toolbox designfilt function

float B2[28] = {
    0.0116401501743713,	-0.0134703590651056,	-0.0186693643877048,
    0.000370332328119637,	0.0204230991127085,	0.00346321019845226,
	-0.0301414616119802,	-0.0175209243128201,	0.0374071646704659,
	0.0411038445631898,	-0.0440680087122671,	-0.0915750039873290,
	0.0483514264679489,	0.313272581126483,	0.450113988572915,
	0.313272581126483,	0.0483514264679489,	-0.0915750039873290,
    -0.0440680087122671,	0.0411038445631898,	0.0374071646704659,
	-0.0175209243128201,	-0.0301414616119802,	0.00346321019845226,
	0.0204230991127085,	0.000370332328119637	-0.0186693643877048,	
    -0.0134703590651056,	0.0116401501743713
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
enum ProcStateECG { INIT_PPG, 
    SEARCH_PEAK_PPG, 
    PEAK_CANDIDATE_PPG } procState;

    int32_t candidatePulseWidth;
    float currentMaxDiff;       // current most negative derivative
    uint32_t indMaxDiff;        // index of current most negative derivative
    uint32_t lastindMaxDiff;    // index of last most negative derivative
    uint16_t RRinterval;       // latest RR interval in ms
    bool heartbeat;
    const float PPG_DER_THRESHOLD = -400;
};
#endif