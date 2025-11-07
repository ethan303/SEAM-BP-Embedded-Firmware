#include <Arduino.h>
#include "MAX86174A/MAX86174A.h"

#define SERIAL_LENGTH 18
#ifndef PPG_H
#define PPG_H

#define DEBUG 1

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
    void sendSerial(uint32_t timestamp, int32_t ppg1, int32_t ppg2, int32_t peak);
    uint8_t msg[SERIAL_LENGTH];
        

// ---------- Driver Object ----------
    MAX86174* ppg_sensor;

// ---------- Sampling / timing ----------
   volatile uint32_t numSamp = 0;
   const uint16_t fs = 200; // Sampling frequency in Hz
   const uint16_t fsInterval = 1000 / fs; // Sampling interval in ms
   const uint16_t numCoefficients = 72; // Number of FIR filter coefficients
   static const uint16_t NA = 3;
   uint32_t peak; // Peak variable for showing on debugging plots

// ---------- Raw / filtered signals ----------
  ppg_sample raw_sample;
  uint32_t sample_timestamp = 0;
  float history[72]; // History buffer for FIR filter
  float filteredSample[72]; // Latest filtered PPG sample
  float filtDerivative[NA]; // Derivative of filtered signal for peak detection


// ---------- Baseline ----------
  float baseline; // Baseline value
  float sumBaseline = 0; // Sum for moving average
  const uint16_t baselineWindow = 128; // Window size for moving average
  uint16_t baselineCount = 0; // Count of samples for moving average


// ---------- FIR Filter Coefficients ----------
 float B[72] = {
0.0001746267517,0.0003200988867,0.0005285800435,0.0007250130875,0.0008292720886,
  0.0007473111036,0.0003963435884,-0.0002622219326,-0.001190433162,-0.002253395738,
  -0.003220523242, -0.00379613624,-0.003680265974, -0.00265072193,-0.0006500149611,
   0.002145466628, 0.005298659671,  0.00814591255, 0.009898805059, 0.009805285372,
   0.007344256155, 0.002413703594,-0.004533523228, -0.01244835369,  -0.0197660476,
   -0.02461261675, -0.02511323988, -0.01975254714,-0.007718846668,  0.01083996333,
    0.03471028432,  0.06169278175,  0.08886901289,   0.1130174324,   0.1311094016,
     0.1407961398,   0.1407961398,   0.1311094016,   0.1130174324,  0.08886901289,
    0.06169278175,  0.03471028432,  0.01083996333,-0.007718846668, -0.01975254714,
   -0.02511323988, -0.02461261675,  -0.0197660476, -0.01244835369,-0.004533523228,
   0.002413703594, 0.007344256155, 0.009805285372, 0.009898805059,  0.00814591255,
   0.005298659671, 0.002145466628,-0.0006500149611, -0.00265072193,-0.003680265974,
   -0.00379613624,-0.003220523242,-0.002253395738,-0.001190433162,-0.0002622219326,
  0.0003963435884,0.0007473111036,0.0008292720886,0.0007250130875,0.0005285800435,
  0.0003200988867,0.0001746267517
    };  // Fpass = 10Hz, Fstop = 20Hz @ Fs = 200Hz, FIR LPF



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
    uint32_t t_pulse_start;
    uint32_t t_pulse_mid;
    uint32_t t_pulse_end;
    int32_t pulse_height;
    int32_t pulse_width;
    bool heartbeat;
    const float PPG_DER_THRESHOLD = -300;
};
#endif