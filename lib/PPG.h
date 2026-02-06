#include <Arduino.h>
#include "MAX86174A/MAX86174A.h"
#include "ppg_bpf_150.h"
#include "definitions.h"

#ifndef PPG_H
#define PPG_H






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

/*
struct ppg_wavelength {
    uint64_t timestamp;
   float lp_history[NBMAX];
    float lpfOutput[NBMAX];
    float bl_buffer[BL_WINDOW_SIZE];
    int current_sample = 0;
    float bl_sum;
    float bl_count;
    float bl_value;
    bool full = false;
    int32_t bl_rm;
    float filteredSample[72];                 // Low-pass filtered output (final filtered signal)
    float filtDerivative[NA];                 // Derivative of filtered signal for peak detection
};  
*/


// Peak detection constants
#define MIN_PEAK_INTERVAL_SAMPLES 89   // Minimum interval between peaks (samples)
#define MAX_BL_WINDOW 50

#define NBMAX 28
#define NA 3


// ============================================================================
// CLASS DECLARATION
// ============================================================================

class PPG {
public:
    // Constructor
    PPG(int wl);
    
    // Initialization
    static void begin();                    // initialize the PPG module
    
    // Main update loop
    void update(float);                          // update the PPG data
    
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

  void lpFilter(float);
  float bl_window_size = 50;

<<<<<<< HEAD
  static const int NUM_WAVELENGTHS = 4;
  // ppg_wavelength wavelength;
  // struct ppg_wavelength wavelengths[NUM_WAVELENGTHS];
=======
  static const int NUM_WAVELENGTHS = 3;
  struct ppg_wavelength wavelengths[NUM_WAVELENGTHS];
>>>>>>> 24ca08b130daee8e6e487d43cb5f976519b8429f


    const uint16_t NB = NBMAX;
    float B[NBMAX] = {
    -0.002006653696,-0.005975075532,-0.003611062188,  0.01062607672,  0.01884616353,
    -0.0009668574203, -0.02431140281,-0.000889534771,  0.04532999545,   0.0189374499,
    -0.07443191856, -0.05996578187,   0.1688641608,   0.4258316755,   0.4258316755,
    0.1688641608, -0.05996578187, -0.07443191856,   0.0189374499,  0.04532999545,
    -0.000889534771, -0.02431140281,-0.0009668574203,  0.01884616353,  0.01062607672,
    -0.003611062188,-0.005975075532,-0.002006653696
    };

    float C[28] = {
     0.2439512040291, 0.001633472887129, 0.001569484890787, 0.001621059248925,
   0.001545779015262, 0.001620955204066, 0.001479602858541, 0.001622713123593,
   0.001827942835582, 0.001677115932978, 0.001690609948801, 0.001659448500861,
   0.001632578229901, 0.001594004243588, 0.001594004243588, 0.001632578229901,
   0.001659448500861, 0.001690609948801, 0.001677115932978, 0.001827942835582,
   0.001622713123593, 0.001479602858541, 0.001620955204066, 0.001545779015262,
   0.001621059248925, 0.001569484890787, 0.001633472887129,   0.2439512040291
};

    bool meas1_ready = false;
    bool meas2_ready = false;
    bool meas3_ready = false;
   // bool meas4_ready = false;
    bool ppg_debug_ready = false;
    uint64_t timestamp;
    float lp_history[NBMAX];
    float lpfOutput[NBMAX];
    int current_sample = 0;
    float bl_sum;
    float bl_count;
    float bl_value;
    bool full = false;
    int32_t bl_rm;
    float filteredSample[72];                 // Low-pass filtered output (final filtered signal)
    float filtDerivative[NA];

    // Baseline removal variables


private:

uint32_t lastWindowTime = 0;
const uint32_t WINDOW_CAPTURE_INTERVAL = 5000; // 5 seconds (5000 ms)
    
    // Peak detection
    void detectPeak();                      // detect peaks in the filtered signal
    void sendSerial(int32_t wl1, int32_t wl2, int32_t wl3, int32_t wl4);
    uint8_t msg[SERIAL_LENGTH];
        
    uint32_t filtIndex;

// ---------- Driver Object ----------
    static MAX86174* ppg_sensor;
    // ---------- Sampling and Timing Constants ----------
   volatile uint32_t numSamp = 0;              // Total samples read all tags
   const uint16_t fs = 250;                 // Sampling frequency in Hz
   const uint16_t fsInterval = 1000 / fs;   // Sampling interval in ms
   const uint16_t numCoefficients = 73;     // Number of FIR filter coefficients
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


  //struct ppg_wavelength ppg_wv[4];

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

// Baseline removal information
   /// float baselineUpdate(ppg_wavelength &wl, float input);
   // int BLcount = 0;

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
