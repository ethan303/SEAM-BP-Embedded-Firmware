#include <Arduino.h>
#include "MAX86174A/MAX86174A.h"
#include "definitions.h"

#ifndef PPG_H
#define PPG_H

// ============================================================================
// STRUCTURES AND CONSTANTS
// ============================================================================

struct PPG_Features {
    uint64_t pulse_height;
    uint64_t pulse_width_ms;
    uint32_t pat;
    uint32_t ptt;
    uint32_t dn_time;
    uint32_t baseline_amplitude;
};

// Peak detection constants
#define MAX_BL_WINDOW 50

#define NBMAX 28
#define NA 3
#define PPG_SAMPLE_RATE_HZ 100
#define MIN_PEAK_INTERVAL_SAMPLES 45
#define DN_SEARCH_MAX_SAMPLES 50

// ============================================================================
// CLASS DECLARATION
// ============================================================================

class PPG {
public:
    PPG();
    PPG(const char* name);

    void update(float input);
    void lpFilter(float input);
    uint32_t getNumSamp() const { return numSamp; }

    const char* label = "PPG";
    uint64_t timestamp;
    float lp_history[NBMAX];
    float filteredSample[NBMAX];
    float filtDerivative[NA];

    int32_t transmit_buffer[100]; // 1 second buffer for transmission
    
    // Initialization
    static void begin();                    // initialize the PPG module

    
    // Window capture functions
    bool getPeakWindow(float* buffer);      // Copy the peak window to provided buffer
    void capturePeakWindow();

    void sendWindow();
    
    void update_baseline();

    // Driver wrappers
    uint16_t checkSamples();
    bool empty();
    void readSample();

    uint64_t pulse_endt;
    uint64_t pulse_st;
    uint64_t prev_pulse_st;
    uint64_t pulse_max;
    uint64_t pulse_height;
    uint64_t pulse_width;
    uint64_t pulse_midt;
    uint64_t prev_pulse_midt;
    uint64_t ppg_rr_int;
    int32_t ppg_hr;
    uint64_t pulseStartTime;



  bool fullWindowReady;     // public so main can access
  bool features_ready = false;  // set when pulse detected, cleared when features sent
  PPG_Features currentFeatures;  // latest features (updated when peak detected)
  void sendfiltSamp();

  float bl_window_size = 50;

    const uint16_t NB = NBMAX;
    float B[NBMAX] = {
        -0.002006653696,-0.005975075532,-0.003611062188,  0.01062607672,  0.01884616353,
        -0.0009668574203, -0.02431140281,-0.000889534771,  0.04532999545,   0.0189374499,
        -0.07443191856, -0.05996578187,   0.1688641608,   0.4258316755,   0.4258316755,
        0.1688641608, -0.05996578187, -0.07443191856,   0.0189374499,  0.04532999545,
        -0.000889534771, -0.02431140281,-0.0009668574203,  0.01884616353,  0.01062607672,
        -0.003611062188,-0.005975075532,-0.002006653696
    };

    bool meas1_ready = false;
    bool meas2_ready = false;
    bool meas3_ready = false;
   // bool meas4_ready = false;
    bool ppg_debug_ready = false;
    int current_sample = 0;
    float bl_sum;
    float bl_count;
    float bl_value;
    bool full = false;
    int32_t bl_rm;


    void collectFeatures();

    // ---------- Peak Detection State Machine ----------
    enum ProcStateECG { 
        INIT_PPG, 
        SEARCH_PEAK_PPG, 
        PEAK_CANDIDATE_PPG,
        UNSTABLE_PPG,
        WAKE_PPG,
        DN_SEARCH
    } procState;

    // Baseline removal variables


private:
    void detectPeak();
    uint32_t dicroticNotchIdx = 0;
    uint16_t dn_search_count = 0;
    float dn_max_deriv = 0;

    volatile uint32_t numSamp = 0;
    const uint16_t fs = PPG_SAMPLE_RATE_HZ;
    const uint16_t fsInterval = 1000 / fs;

    static const uint16_t HISTORY_BUFFER_SIZE = 1250;
    float filteredHistory[HISTORY_BUFFER_SIZE];
    float derivativeHistory[HISTORY_BUFFER_SIZE];
    uint64_t historyTimestamps[HISTORY_BUFFER_SIZE];
    uint16_t historyWriteIndex = 0;
    bool historyInitialized = false;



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


    
    enum ProcStateECG prevProcState;

    uint16_t unstable_good_count = 0;
    uint32_t n_bl = 0;
    uint64_t sum_bl = 0;
    uint32_t bl_diff_history[5];
    bool skip_peak;

    // ---------- Peak Detection Variables ----------
    int32_t candidatePulseWidth;
    float currentMaxDiff;
    uint32_t indMaxDiff;
    uint32_t lastindMaxDiff;
    float currentMaxSlopeVal;
    bool heartbeat;
    float PPG_DER_THRESHOLD = -400;
    float diagMinDeriv = 0;
    float diagMaxDeriv = 0;

    uint32_t preZeroCrossInd = 0;
    uint32_t postZeroCrossInd = 0;
    float pulseStartVal;

    static const uint8_t MAX_ZERO_CROSSINGS = 50;
    uint64_t pulseStartIndices[MAX_ZERO_CROSSINGS];
    uint64_t pulseStartValues[MAX_ZERO_CROSSINGS];
    uint64_t pulseEndIndices[MAX_ZERO_CROSSINGS];
    uint64_t pulseEndValues[MAX_ZERO_CROSSINGS];
    uint8_t numPulseStarts = 0;
    uint8_t numPulseEnds = 0;

    static const uint8_t MAX_FEATURE_BUFFER = 5;
    uint64_t pulseWidths[MAX_FEATURE_BUFFER];
    uint64_t pulseHeights[MAX_FEATURE_BUFFER];
    uint64_t pulseMid[MAX_FEATURE_BUFFER];
    uint64_t dicroticNotch[MAX_FEATURE_BUFFER];
    uint64_t rrIntervals[MAX_FEATURE_BUFFER];
    uint8_t featureWriteIndex = 0;
    uint8_t numFeatures = 0;


    uint64_t lastPulseStartTime = 0;
    uint32_t lastPulseStartIndex = 0;
    float lastPulseStartVal = 0;

    static const uint16_t CSV_BUF_SIZE = 60;
    static const uint16_t CSV_OUTPUT_DELAY = 50;  // Delay output so retroactive flags land on correct sample
    struct CsvLine {
        uint32_t numSamp;
        uint64_t timestamp;
        float filteredSample;
        int peakFlag;
        int startFlag;
        int endFlag;
        int dicroticNotchFlag;
        float rawDeriv;
        uint32_t blDiff;
    };
    CsvLine csvBuf[CSV_BUF_SIZE];
};

#endif
