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
  uint32_t rr_interval_ms;
  uint32_t r_peak_amplitude;
  int64_t baseline_amplitude;
};


    ECG(); // constructor
    
    void begin(); // initialize the ECG module
    void reset(); // re-anchor: clear all buffers and restart state machine from INIT
    void update(int32_t); // update the ECG data
    bool ecg_debug_ready;
    bool ecg_features_ready;
    uint64_t curr_abs_peak_time;
    uint32_t curr_hrv_ms;
    uint32_t curr_heart_rate_bpm;

    struct ecg_features ECG_Features;

    uint32_t transmit_buffer[200]; // Buffer for transmission after peak detection

    bool ds_samp_ready = false;
    int32_t ds_sample;
    uint32_t nsamp_ds = 0;

    int32_t raw_sample = 0;

    // Driver object for ADC
    SfeADS1219ArdI2C ads1219;

    ble_packet ecg_ble_packet;
    

    // State machine enums
    rpeak_state_t prev_rpeak_state;
    rpeak_state_t rpeak_state = INIT; // So main can access it

    bool bad_rr = false;
    bool wf_ready = false;


    // Constants (all run at FS_L = 200 Hz)
    static const int RP_XFILT_LEN  = RAW_WINDOW_SIZE;   // raw sample history for IIR LPF
    static const int RP_YFILT_LEN  = 50;   // LPF output history (MWI uses y[16], y[17], y[32])
    static const int RP_ZFILT_LEN  = 2;    // MWI/BPF output (z[0], z[1] for slope)
    static const int RP_LENGTH     = 5;    // detected-peak ring buffer length
    static const int RP_Z_TO_Y_DELAY = 16;
    static const int RP_Y_TO_X_DELAY = 3;
    static const int RP_RAW_PEAK_INDEX = RP_Z_TO_Y_DELAY + RP_Y_TO_X_DELAY + 1;
    static const int RP_PIPELINE_DELAY = RP_Z_TO_Y_DELAY + RP_Y_TO_X_DELAY + 1; // 20 samples
    // Public filter buffer
    int32_t rp_x[RP_XFILT_LEN];  // raw 200 Hz history

private:
  // Raw data processing (from ADS1219)
  void firFilter(int32_t); // apply FIR filter to the 1kHz data

  // Feature extraction & R-Peak detection functions
  void rpeak_filter(int32_t);       // IIR LPF + MWI filter chain (runs at 200 Hz on ds_sample)
  int32_t detect_rpeak();    // R-peak state machine, returns RR interval in samples (0 = no peak)
  void extract_features(uint16_t rr_int, uint32_t offset);
  void update_hrv(int32_t rr); // input is rr in ms
  void update_baseline(); // update the baseline in 50 sample windows for motion artifact detection
  void get_transmission_window();


// Sampling/timing

  volatile uint64_t nsamp = 0;
  uint16_t nsamp_target = 0;
  bool window_wait = false;
  uint32_t init_counter = 0;

  const uint16_t fs = 1000; // Sampling frequency in Hz (1000)
  const uint16_t fsInterval = 1000 / fs; // Sampling interval in ms

// Raw / filtered signals (1 kHz oversampled)
  float raw_buf[HF_LPF_L]; // History buffer for FIR anti-alias LPF
  float ecg_hf_lpf_buf[HF_LPF_L];
  float ecg_data_buf[HF_LPF_L];
  uint8_t ds_count = 0;
  int64_t ds_sum = 0;


// Baseline (1 kHz domain)
  float baseline; // Baseline value
  float sum_baseline = 0; // Sum for moving average
  uint16_t n_baseline = 0; // Counts up to 50 for window
  int32_t bl_diff_history[5];


//  HRV
  int32_t hrv_buf[HRV_WIN]; // Keep larger history here
  uint32_t hrv_idx = 0;
  uint8_t hrv_count = 0;


// R-Peak Detection Variables
// Algorithm ported from offline program ecg_r_peak.cpp

  

  // Filter buffers
  
  int32_t rp_y[RP_YFILT_LEN];  // IIR LPF output
  int32_t rp_z[RP_ZFILT_LEN];  // MWI/BPF output

  

  // Slope detection
  bool NewSlopeRise = false;
  bool OldSlopeRise = false;

  // INIT state vars
  int32_t rp_max_sample = 0;
  int64_t rp_avg_sample = 0;
  int32_t rp_initial_threshold = 0;

  // Peak / RR tracking
  struct rp_peak_t {
      int32_t peak_val;
      uint32_t peak_time;
  };
  rp_peak_t rp_buf[RP_LENGTH];
  int32_t rr_ints[RP_LENGTH];
  uint32_t rp_num_init_peaks = 0;
  uint32_t rp_num_false_peaks = 0;
  int64_t  rp_noise_estimate = 0;

  // Adaptive thresholds
  int32_t  npkf = 0;      // noise peak factor
  int32_t  spkf = 0;      // signal peak factor
  int32_t  peakf = 0;     // detection threshold = npkf + 0.5*(spkf-npkf)
  uint32_t rr_low  = 0;   // sample index: start of expected next-peak window
  uint32_t rr_high = 0;   // sample index: end of expected next-peak window
  uint32_t rr_missed = 0; // sample index: missed-beat threshold

  // SEARCH_PEAK vars
  int32_t  rp_value = 0;
  int32_t  rp_max_candidate = -99999;
  uint32_t rp_max_candidate_time = 0;
  int32_t  rp_det = 0;
  /** Valid entries in rr_ints[0 .. rr_int_count-1] for running RR average in SEARCH_PEAK. Set from LEARNING n_intervals. */
  uint32_t rr_int_count = 0;


  bool skip_first_peak = false; // Set after LEARNING/UNSTABLE/WAKE exit; first peak anchors only

};
#endif
