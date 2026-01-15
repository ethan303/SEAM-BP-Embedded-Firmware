#include <Arduino.h>
#include "MAX86174A/MAX86174A.h"
#include "ppg_lpf_250hz_new.h"
#include "ppg_hpf_250hz_new.h"

#define SERIAL_LENGTH 18
#ifndef PPG_H
#define PPG_H

#define DEBUG 1

// ============================================================================
// STRUCTURES AND CONSTANTS
// ============================================================================

// PPG Features structure (filled when peak is detected) - must be defined before class
struct PPG_Features {
    int32_t ppg_hr;      // ppg heart rate (BPM)
    uint64_t ppg_rr_int;    // ppg RR interval (ms)
    uint64_t pulse_st;   // pulse start time (ms)
    uint64_t pulse_midt; // pulse mid time (ms) - Peak/Max Slope time
    uint64_t pulse_endt; // pulse end time (ms)
    uint64_t pulse_height;  // Amplitude from start to peak
    uint64_t pulse_width;   // Width from start to end (ms)
    float ppg_hrv;       // Placeholder for HRV (requires more data)
};

struct ppg_wavelength {
    uint64_t timestamp;
    float history[73];
    float hpfOutput[73];
    float hpfHistory[73];
    float filteredSample[73];
};

    

// Peak detection constants
#define MIN_PEAK_INTERVAL_SAMPLES 100   // Minimum interval between peaks (samples)

// ============================================================================
// CLASS DECLARATION
// ============================================================================

class PPG {
public:
    // Constructor
    PPG();
    
    // Initialization
    void begin();                           // initialize the PPG module
    
    // Main update loop
    void update();                          // update the PPG data
    
    // Window capture functions
    bool getPeakWindow(float* buffer);      // Copy the peak window to provided buffer
    void capturePeakWindow();

    void sendWindow();
    
    // Driver wrappers
    uint16_t checkSamples();
    bool empty();
    void readSample();

  bool fullWindowReady;     // public so main can access
  void sendfiltSamp();

  static const int NUM_WAVELENGTHS = 4;
    struct ppg_wavelength wavelengths[NUM_WAVELENGTHS];

private:

uint32_t lastWindowTime = 0;
const uint32_t WINDOW_CAPTURE_INTERVAL = 5000; // 5 seconds (5000 ms)
    // Filter functions
    void hpfFilter(ppg_wavelength &wl, float input);                       // apply high-pass FIR filter to the raw sample
    void lpfFilter(ppg_wavelength &wl);                       // apply low-pass FIR filter to the HPF output
    
    // Peak detection
    void detectPeak();                      // detect peaks in the filtered signal
    void sendSerial(int32_t wl1, int32_t wl2, int32_t wl3, int32_t wl4);
    uint8_t msg[SERIAL_LENGTH];
        
    uint32_t filtIndex;

// ---------- Driver Object ----------
    MAX86174* ppg_sensor;

    
    // ---------- Sampling and Timing Constants ----------
   volatile uint32_t numSamp = 0;              // Total samples read all tags
   const uint16_t fs = 250;                 // Sampling frequency in Hz
   const uint16_t fsInterval = 1000 / fs;   // Sampling interval in ms
   const uint16_t numCoefficients = 73;     // Number of FIR filter coefficients
   static const uint16_t NA = 3;
   float maxDiff;                         // Peak variable for showing on debugging plots
   
   
   uint32_t testMaxDiff;                     // debugging variable - visualize middle of slope
   uint32_t testPeak;                        // debugging variable - visualize start of slope
   uint32_t testEnd;                         // debugging variable - visualize end of slope

// ---------- Raw / filtered signals ----------
  ppg_sample raw_sample;
  uint64_t sample_timestamp = 0;
  float history[72];                        // History buffer for HPF (raw input samples)
  float hpfHistory[72];                     // History buffer for LPF (HPF output samples)
  float hpfOutput[72];                      // High-pass filtered output buffer
  float filteredSample[72];                 // Low-pass filtered output (final filtered signal)
  float filtDerivative[NA];                 // Derivative of filtered signal for peak detection


  struct ppg_wavelength ppg_wv[4];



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
};  // HPF: Sampling freq = 250 Hz, Fstop = 0.1 Hz, Fpass = 0.5 Hz

    // ---------- Window Buffers ----------
static const uint16_t WINDOW_SIZE = 125;      // Size of the sliding window, 0.5 seconds at 250 Hz
static const uint16_t PRE_PEAK = 62;         // Samples before the peak

float windowBuffer[WINDOW_SIZE];              // Circular buffer for the sliding window
uint16_t windowIndex = 0;                     // Current index in the circular buffer
bool windowSend = false;                      // Flag to indicate if window is ready to send
float peakWindow[WINDOW_SIZE];                // Output window around detected peak
volatile bool capturingWindow = false;        // Flag to pause writes during window capture
float fiveSecWindow[1250];                    // Full 5 second window buffer
uint16_t fiveSecIndex;                        // current index in 5 second buffer                    

    // ---------- History Buffers (Circular) ----------
    static const uint16_t HISTORY_BUFFER_SIZE = 1250;  // Store last 5 seconds (1250 samples at 250 Hz)
    float filteredHistory[HISTORY_BUFFER_SIZE];        // Circular buffer for filtered samples
    float derivativeHistory[HISTORY_BUFFER_SIZE];      // Circular buffer for derivatives
    uint64_t historyTimestamps[HISTORY_BUFFER_SIZE];    // Circular buffer for timestamps
uint16_t historyWriteIndex = 0;                   // Write index for history buffer
bool historyInitialized = false;                   // Flag when history buffer is full

    

    // ---------- Peak Detection State Machine ----------
    enum ProcStateECG { 
        INIT_PPG, 
    SEARCH_PEAK_PPG, 
        PEAK_CANDIDATE_PPG 
    } procState;

    // ---------- Peak Detection Variables ----------
    int32_t candidatePulseWidth;
    float currentMaxDiff;                     // current most negative derivative
    uint32_t indMaxDiff;                      // index of current most negative derivative
    uint32_t lastindMaxDiff;                  // index of last most negative derivative
    float currentMaxSlopeVal;                 // value at maximum slope
    bool heartbeat;                           // flag for heartbeat detection
    float PPG_DER_THRESHOLD = -150;           // derivative threshold for peak detection

    // Slope tracking buffer
    static const uint8_t MAX_SLOPE_BUFFER = 10;   // Size of the max slope buffer
    uint32_t slopeIndices[MAX_SLOPE_BUFFER];      // Buffer to store indices of detected maximum slopes
    float slopeValues[MAX_SLOPE_BUFFER];          // Buffer to store slope values at detected maximum slopes
    uint32_t numSlopes = 0;                       // Number of slopes stored in the buffer

    // ---------- Pulse Tracking Variables ----------
    // Zero crossing indices
    uint32_t preZeroCrossInd = 0;             // Pre-zero crossing index (pulse start)
    uint32_t postZeroCrossInd = 0;            // Post-zero crossing index (pulse end)
    float pulseStartVal;                      // Value at pulse start
    
    // Pulse start/end buffers
    static const uint8_t MAX_ZERO_CROSSINGS = 50;  // Size of zero crossing buffer (circular)
    uint64_t pulseStartIndices[MAX_ZERO_CROSSINGS];  // Buffer to store zero crossing indices
    uint64_t pulseStartValues[MAX_ZERO_CROSSINGS];   // Buffer to store zero crossing timestamps
    uint64_t pulseEndIndices[MAX_ZERO_CROSSINGS];    // Buffer to store zero crossing indices
    uint64_t pulseEndValues[MAX_ZERO_CROSSINGS];     // Buffer to store zero crossing timestamps 
    uint8_t numPulseStarts = 0;                  // Number of zero crossings in buffer
    uint8_t numPulseEnds = 0;                    // Number of zero crossings in buffer


    static const uint8_t MAX_FEATURE_BUFFER = 5; // Example size
    uint64_t pulseWidths[MAX_FEATURE_BUFFER];
    uint64_t pulseHeights[MAX_FEATURE_BUFFER];
    uint64_t pulseMid[MAX_FEATURE_BUFFER];
    uint64_t rrIntervals[MAX_FEATURE_BUFFER];
    uint8_t featureWriteIndex = 0; // The index for writing new features
    uint8_t numFeatures = 0;   
    
    void sendFeatures();

    // Current features
    PPG_Features currentFeatures;             // Current PPG features (updated when peak detected)
    uint64_t lastPulseStartTime = 0;         // last pulse start time
};

#endif
