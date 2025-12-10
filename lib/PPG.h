#include <Arduino.h>
#include "MAX86174A/MAX86174A.h"

#define SERIAL_LENGTH 22
#ifndef PPG_H
#define PPG_H

#define DEBUG 1

// PPG Features structure (filled when peak is detected) - must be defined before class
struct PPG_Features {
    float timeOfPeak_ms;              // Time of peak (ms)
    float timeOfMaxDerivative_ms;     // Time of max derivative (ms)
    float maxSlopeValue;               // Maximum derivative value
    float pulseWidth_ms;               // Pulse width (ms)
    float pulseHeight;                 // Pulse height (amplitude)
    float dicroticNotchTime_ms;        // Time of dicrotic notch (ms)
    float dicroticNotchValue;          // Amplitude of dicrotic notch
    bool valid;                        // True if all features are valid
};
#define MIN_ZERO_CROSSING_INTERVAL 100  // Minimum interval between zero crossings (samples)
#define MIN_PEAK_INTERVAL_SAMPLES 60   // Minimum interval between peaks (samples)
#define MIN_PREV_DERIVATIVE_VALUE 1.0  // Minimum derivative value before peak
#define MIN_DERIVATIVE_DIFF 20.0      // Maximum difference in derivative values around peak

class PPG {
public:

    PPG(); // constructor
    
    void begin();                           // initialize the PPG module
    void update();                          // update the PPG data
    float getFilteredSample();              // get the latest filtered PPG sample
    uint16_t getInterval();                 // get the latest interval
    bool peakDetected();                    // Flag if a new peak is detected
    bool getPeakWindow(float* buffer);      // Copy the peak window to provided buffer
    void capturePeakWindow();
    
    // Getter for PPG features
    struct PPG_Features getFeatures();      // Get current PPG features
    
    // Driver wrappers
    uint16_t checkSamples();
    bool empty();
    void readSample();

private:

    void hpfFilter();                       // apply high-pass FIR filter to the raw sample
    void lpfFilter();                       // apply low-pass FIR filter to the HPF output
    void detectPeak();                      // detect peaks in the filtered signal
    void detectDicroticNotch();             // detect dicrotic notch in the filtered signal
    void extractPPGFeatures();              // extract all PPG features when peak detected
    void sendSerial(uint32_t timestamp, int32_t ppg1);
    uint8_t msg[SERIAL_LENGTH];
        

// ---------- Driver Object ----------
    MAX86174* ppg_sensor;

// ---------- Sampling / timing ----------
   volatile uint32_t numSamp = 0;              // Total samples read all tags
   const uint16_t fs = 250;                 // Sampling frequency in Hz
   const uint16_t fsInterval = 1000 / fs;   // Sampling interval in ms
   const uint16_t numCoefficients = 72;     // Number of FIR filter coefficients
   static const uint16_t NA = 3;
   uint32_t maxDiff;                           // Peak variable for showing on debugging plots
   uint32_t peak;

// ---------- Raw / filtered signals ----------
  ppg_sample raw_sample;
  uint32_t sample_timestamp = 0;
  float history[72];                        // History buffer for HPF (raw input samples)
  float hpfHistory[72];                     // History buffer for LPF (HPF output samples)
  float hpfOutput[72];                      // High-pass filtered output buffer
  float filteredSample[72];                 // Low-pass filtered output (final filtered signal)
  float filtDerivative[NA];                 // Derivative of filtered signal for peak detection



// ---------- LP FIR Filter Coefficients ----------
float LP_B[72] = {
   -0.009248581398734,-0.003947648393941,-0.004113531935583,-0.003722375404171,
   -0.002682902152646,-0.000959816105085, 0.001397513455473, 0.004264029956923,
    0.007429030682966,  0.01061881468404,  0.01349737738346,   0.0157163618411,
     0.01694474762019,  0.01692704267448,  0.01547691955422,  0.01256178274006,
    0.008310101184229, 0.002982504588544,-0.002972603165427,-0.009004845629786,
    -0.01445642479565, -0.01864963226512, -0.02092624229357, -0.02073013329964,
    -0.01765256875334,  -0.0115014719608,-0.002320462783878, 0.009584584582856,
      0.0236697367075,  0.03916152171694,  0.05514086891197,  0.07058644150985,
     0.08447222242538,  0.09584603710616,   0.1039105817679,   0.1080928358508,
      0.1080928358508,   0.1039105817679,  0.09584603710616,  0.08447222242538,
     0.07058644150985,  0.05514086891197,  0.03916152171694,   0.0236697367075,
    0.009584584582856,-0.002320462783878,  -0.0115014719608, -0.01765256875334,
    -0.02073013329964, -0.02092624229357, -0.01864963226512, -0.01445642479565,
   -0.009004845629786,-0.002972603165427, 0.002982504588544, 0.008310101184229,
     0.01256178274006,  0.01547691955422,  0.01692704267448,  0.01694474762019,
      0.0157163618411,  0.01349737738346,  0.01061881468404, 0.007429030682966,
    0.004264029956923, 0.001397513455473,-0.000959816105085,-0.002682902152646,
   -0.003722375404171,-0.004113531935583,-0.003947648393941,-0.009248581398734
}; // LPF: Sampling freq = 250 Hz, Fstop = 15 Hz, Fpass = 12 Hz, density factor = 100

// ---------- HP FIR Filter Coefficients ----------
float HP_B[72] = {
    -0.2540151927947,-0.009966904299866, -0.01018534549182, -0.01044874331632,
   -0.01070802045656,  -0.0110136857528, -0.01132552876764, -0.01170144070933,
   -0.01206059077225, -0.01249200467444, -0.01292886029757, -0.01341750651131,
   -0.01394555840803, -0.01451266090339, -0.01509645538478, -0.01581478553578,
   -0.01652656013465, -0.01741812223229, -0.01834042136991,  -0.0197319336217,
   -0.02071785588736, -0.02207682140593, -0.02376918589096, -0.02559452424089,
   -0.02782340965013,  -0.0304203544025, -0.03361799531323, -0.03753114421097,
   -0.04252232642677, -0.04904049206479,  -0.0579269065995, -0.07080744806139,
   -0.09099353706626,  -0.1273023788969,  -0.2122485375333,  -0.6366139835725,
     0.6366139835725,   0.2122485375333,   0.1273023788969,  0.09099353706626,
    0.07080744806139,   0.0579269065995,  0.04904049206479,  0.04252232642677,
    0.03753114421097,  0.03361799531323,   0.0304203544025,  0.02782340965013,
    0.02559452424089,  0.02376918589096,  0.02207682140593,  0.02071785588736,
     0.0197319336217,  0.01834042136991,  0.01741812223229,  0.01652656013465,
    0.01581478553578,  0.01509645538478,  0.01451266090339,  0.01394555840803,
    0.01341750651131,  0.01292886029757,  0.01249200467444,  0.01206059077225,
    0.01170144070933,  0.01132552876764,   0.0110136857528,  0.01070802045656,
    0.01044874331632,  0.01018534549182, 0.009966904299866,   0.2540151927947
}; // HPF: Sampling freq = 250 Hz, Fstop = 0.1 Hz, Fpass = 0.5 Hz


// --------- Window ----------
static const uint16_t WINDOW_SIZE = 250;      // Size of the sliding window
static const uint16_t PRE_PEAK = 125;         // Samples before the peak
static const uint16_t POST_PEAK = 124;        // Samples after the peak

float windowBuffer[WINDOW_SIZE];              // Circular buffer for the sliding window
uint16_t windowIndex = 0;                     // Current index in the circular buffer
bool windowSend = false;                      // Flag to indicate if window is ready to send
float peakWindow[WINDOW_SIZE];                // Output window around detected peak
volatile bool capturingWindow = false;        // Flag to pause writes during window capture

// last processed information
//uint32_t lastZeroCrossingIndex = 0;           // Index of the last zero crossing
uint32_t lastPeakIndex = 0;                   // Index of the last detected peak

// current tracked information
float    currentPeakValue = 0.0;              // Value of the current peak being evaluated
uint32_t currentPeakIndex = 0;                // Index of the current peak being evaluated

// circular buffer to store previous peak timestamps
static const uint8_t MAX_PEAKS_BUFFER = 50;   // Size of the peak buffer
uint32_t peakIndices[MAX_PEAKS_BUFFER];       // Buffer to store indicies of detected peaks
float peakValues[MAX_PEAKS_BUFFER];           // Buffer to store values of detected peaks
uint32_t numPeaks = 0;                        // Number of peaks stored in the buffer

static const uint8_t MAX_SLOPE_BUFFER = 10;   // Size of the max slope buffer
uint32_t slopeIndices[MAX_SLOPE_BUFFER];      // Buffer to store indicies of detected maximum slopes
float slopeValues[MAX_SLOPE_BUFFER];          // Buffer to store slope values at detected maximum slopes
uint32_t numSlopes = 0;                       // Number of slopes stored in the buffer

// Zero crossing tracking (circular buffer)
// At 250 Hz, 5 seconds = 1250 samples. With min interval of 60 samples between crossings,
// we can have up to ~20 crossings in 5 seconds. Using 50 for safety margin.
//static const uint8_t MAX_ZERO_CROSSINGS = 50;  // Size of zero crossing buffer (circular)
//uint32_t zeroCrossingIndices[MAX_ZERO_CROSSINGS];  // Buffer to store zero crossing indices
//uint32_t zeroCrossingTimestamps[MAX_ZERO_CROSSINGS]; // Buffer to store zero crossing timestamps
//uint8_t zeroCrossingWriteIndex = 0;            // Write index for circular buffer
//uint8_t numZeroCrossings = 0;                 // Number of zero crossings in buffer
//uint32_t lastProcessedZeroCrossing = 0;       // Last zero crossing index that was processed for dicrotic notch

// History buffers for feature extraction (circular buffers)
static const uint16_t HISTORY_BUFFER_SIZE = 1250;  // Store last 5 seconds (1250 samples at 250 Hz) for feature extraction
float filteredHistory[HISTORY_BUFFER_SIZE];       // Circular buffer for filtered samples
float derivativeHistory[HISTORY_BUFFER_SIZE];     // Circular buffer for derivatives
uint32_t historyTimestamps[HISTORY_BUFFER_SIZE];  // Circular buffer for timestamps
uint16_t historyWriteIndex = 0;                   // Write index for history buffer
bool historyInitialized = false;                   // Flag when history buffer is full

// Dicrotic notch detection
static const uint16_t DICROTIC_NOTCH_SEARCH_BEFORE = 20;  // Search this many samples before zero crossing
static const uint16_t DICROTIC_NOTCH_SEARCH_WINDOW = 15;  // Search window size
float dicroticNotchValue = 0.0;                  // Value of detected dicrotic notch
uint32_t dicroticNotchTime = 0;                  // Time of detected dicrotic notch
bool dicroticNotchDetected = false;              // Flag if dicrotic notch detected

PPG_Features currentFeatures;         // Current PPG features (updated when peak detected)




// ---------- R-peak detection ----------
enum ProcStateECG { INIT_PPG, 
    SEARCH_PPG, 
    MAXSLOPE_CANDIDATE_PPG,
    PEAK_CANDIDATE_PPG } procState;

    int32_t candidatePulseWidth;
    float currentMaxDiff;                     // current most negative derivative
    uint32_t indMaxDiff;                      // index of current most negative derivative
    uint32_t lastindMaxDiff;                  // index of last most negative derivative
    uint32_t currentMaxSlopeIndex = 0;        // index of current maximum negative slope
    float currentMaxSlopeValue = 0;           // value of current maximum negative slope
    uint16_t RRinterval;                      // latest RR interval in ms
    const uint16_t MIN_RR_INTERVAL_MS = 500;  // Minimum RR interval (120 BPM)
    const uint16_t MAX_RR_INTERVAL_MS = 1500; // Maximum RR interval (40 BPM)
    uint32_t t_pulse_start;                   // time of pulse start
    uint32_t t_pulse_mid;                     // time of pulse midpoint (maximum derivative)
    uint32_t t_pulse_end;                     // time of pulse end 
    int32_t pulse_height;                     // height of the detected pulse
    int32_t pulse_width;                      // width of the detected pulse
    bool heartbeat;                           // flag for heartbeat detection
    const float PPG_DER_THRESHOLD = -150;     // derivative threshold for peak detection
    
    // Previous peak information for baseline calculation
    uint32_t prevPeakIndex = 0;               // Index of previous peak
    uint32_t prevPeakTime = 0;                // Time of previous peak
    float prevBaseline = 0.0;                  // Baseline from previous peak
};
#endif