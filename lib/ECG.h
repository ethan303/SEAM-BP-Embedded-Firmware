#ifndef ECG_H
#define ECG_H

#include <Arduino.h>
#include "ArduinoJson.h"
#include "Sparkfun_ADS1219.h"
#include "definitions.h"
#include "filters/ecg_lpf_hf.h"
#include "NimBLEDevice.h"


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

// ble_packet / ble_packet_type live in definitions.h (shared with main for BLE queue)


    ECG(); // constructor
    
    void begin(); // initialize the ECG module
    void update(int32_t); // update the ECG data
    float getFilteredSample(); // get the latest filtered ECG sample
    uint16_t getRRInterval(); // get the latest RR interval
    bool RpeakDetected(); // Flag if a new R-peak is detected
    bool getPeakWindow(float* buffer); // Copy the peak window to provided buffer
    int32_t rawSample; // Latest raw ECG sample
    bool ecg_debug_ready;



    // FIFO Variables & Functions
    volatile uint32_t fifo_size = 0;
    int32_t ecg_fifo[ECG_LEN];
    volatile int32_t fifo_head = 0;
    volatile int32_t fifo_tail = 0;
    void pushSample(int32_t);
    bool getSample(int32_t&);

    bool feature_ready = false; // Signals to main code task to send data struct to RTOS queue
    struct ecg_features ECG_Features;
    struct ecg_feature_packet ECG_feature_packet;

    uint64_t timestamp = 0;
    float fractional_ms = 0;

    
    bool pt_samp_ready = false;
    int32_t pt_sample;
    uint32_t nsamp_pt = 0;

    

    bool ml_send = false;

    int32_t ml_sample;

    // Driver object
    SfeADS1219ArdI2C ads1219;

private:
    void baselineUpdate(); // update the baseline using a moving average filter
    void firFilter(); // apply FIR filter to the raw sample
    void sendSerialECG(int32_t wl1, int32_t wl2, int32_t wl3, int32_t ecg);

    // New R-peak algorithm
    void rpeakFilter();       // IIR LPF + MWI filter chain (runs at 200 Hz on pt_sample)
    int32_t detectRPeak();    // R-peak state machine, returns RR interval in samples (0 = no peak)
    void extractFeatures(uint32_t raw_peak_offset, int rr_int);
    void updateHRV(int32_t rr); // input is rr in ms

    // Debug features function (dumps full window with extracted features marked)
    void printDebugFeatures(int32_t, int32_t, int32_t, int32_t);

    uint8_t msg[SERIAL_LENGTH];


// ---------- Sampling / timing ----------

    volatile uint32_t nsamp = 0;

    const uint16_t fs = FS; // Sampling frequency in Hz (1000)
    const uint16_t fsInterval = 1000 / fs; // Sampling interval in ms

// ---------- Raw / filtered signals (1 kHz domain) ----------
  float raw_buf[HF_LPF_L]; // History buffer for FIR anti-alias LPF
  float ecg_hf_lpf_buf[HF_LPF_L];
  float ecg_data_buf[HF_LPF_L];
  uint8_t ds_count = 0;
  int64_t ds_sum = 0;


// ---------- Baseline (1 kHz domain) ----------
  float baseline; // Baseline value
  float sumBaseline = 0; // Sum for moving average
  const uint16_t baselineWindow = 256; // Window size for moving average
  uint16_t baselineCount = 0; // Count of samples for moving average


// ---------- 200 Hz Window for Feature Extraction ----------
  static const uint16_t WINDOW_SIZE = 500; // Circular buffer size for raw 200 Hz samples
  int32_t windowPT[WINDOW_SIZE]; // Circular buffer of raw decimated 200 Hz signal
  uint32_t PTIndex = 0;


// ---------- HRV ----------
  int32_t hrv_buf[HRV_WIN]; // Keep larger history here
  uint32_t hrv_idx = 0;
  uint8_t hrv_count = 0;


// ====================================================================
//  New R-peak Detection Algorithm (replaces old Pan-Tompkins chain)
//  Ported from misc/ecg_misc/ecg_r_peak.cpp offline reference
// ====================================================================

  // --- Constants (all at FS_PT = 200 Hz) ---
  static const int RP_XFILT_LEN  = 25;   // raw sample history for IIR LPF
  static const int RP_YFILT_LEN  = 50;   // LPF output history (MWI uses y[16], y[17], y[32])
  static const int RP_ZFILT_LEN  = 2;    // MWI/BPF output (z[0], z[1] for slope)
  static const int RP_LENGTH     = 5;    // detected-peak ring buffer length
  static const int RP_Z_TO_Y_DELAY = 16;
  static const int RP_Y_TO_X_DELAY = 3;
  static const int RP_RAW_PEAK_INDEX = RP_Z_TO_Y_DELAY + RP_Y_TO_X_DELAY + 1;
  static const int RP_PIPELINE_DELAY = RP_Z_TO_Y_DELAY + RP_Y_TO_X_DELAY + 1; // 20 samples
  static const int32_t RP_RR_MIN_SAMPLES = (int32_t)(0.35 * FS_PT); // ~70 (max ~171 bpm)
  static const int32_t RP_RR_MAX_SAMPLES = (int32_t)(1.50 * FS_PT); // ~300 (min ~40 bpm)

  // --- Filter buffers ---
  int32_t rp_x[RP_XFILT_LEN];  // raw 200 Hz history
  int32_t rp_y[RP_YFILT_LEN];  // IIR LPF output
  int32_t rp_z[RP_ZFILT_LEN];  // MWI/BPF output

  // --- State machine ---
  enum rpeak_state_t { RP_INIT, RP_LEARNING, RP_SEARCH_PEAK };
  rpeak_state_t rpeak_state = RP_INIT;

  // --- Slope detection ---
  bool rp_NewSlopeRise = false;
  bool rp_OldSlopeRise = false;

  // --- INIT state vars ---
  int32_t rp_max_sample = 0;
  int64_t rp_avg_sample = 0;
  int32_t rp_initial_threshold = 0;

  // --- Peak / RR tracking ---
  struct rp_peak_t {
      int32_t peak_val;
      uint32_t peak_time;
  };
  rp_peak_t rp_buf[RP_LENGTH];
  int32_t rp_rr_ints[RP_LENGTH];
  uint32_t rp_num_init_peaks = 0;
  uint32_t rp_num_false_peaks = 0;
  int64_t  rp_noise_estimate = 0;

  // --- Adaptive thresholds ---
  int32_t  rp_npkf = 0;      // noise peak factor
  int32_t  rp_spkf = 0;      // signal peak factor
  int32_t  rp_peakf = 0;     // detection threshold = npkf + 0.5*(spkf-npkf)
  uint32_t rp_rr_low  = 0;   // sample index: start of expected next-peak window
  uint32_t rp_rr_high = 0;   // sample index: end of expected next-peak window
  uint32_t rp_rr_missed = 0; // sample index: missed-beat threshold

  // --- SEARCH_PEAK vars ---
  int32_t  rp_value = 0;
  int32_t  rp_max_candidate = -99999;
  uint32_t rp_max_candidate_time = 0;
  int32_t  rp_det = 0;

};
#endif
