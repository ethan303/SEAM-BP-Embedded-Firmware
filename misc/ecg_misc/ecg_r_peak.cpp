#include <iostream>
#include <fstream>
#include <string>
#include <cstdint>
#include <cmath>

#define FS 200
#define MWI_LENGTH 30
#define XFILT_LEN 200
#define YFILT_LEN 50
#define ZFILT_LEN 2
#define RP_LENGTH 5
#define DERIVATIVE_HISTORY 5
#define WINDOW_SIZE 400 // 2s at 200Hz
#define BUF_SIZE 50000  // Large buffers for full filter output and true-peak spikes
#define BASELINE_WINDOW 50  // window size for baseline (mean), non-circular

const int Z_TO_Y_DELAY = 16; // Since z computation uses y[16], half of filter
const int Y_TO_X_DELAY = 3; 
const int RAW_PEAK_INDEX = Z_TO_Y_DELAY + Y_TO_X_DELAY + 1;
// Raw sample index that produced current z[0]: pipeline delay = Z_TO_Y_DELAY + Y_TO_X_DELAY; peak is at z[1] so -1 more
const int PIPELINE_DELAY_SAMPLES = Z_TO_Y_DELAY + Y_TO_X_DELAY + 1;  // 20: raw index for "current" z is nsamp - 20

enum PeakState {INIT, LEARNING, SEARCH_PEAK, SEARCH_BACK};
enum ECGState {INIT_FILTERS, RPEAK_DETECT};
PeakState peak_state;
ECGState ecg_state;

// Processing buffers
int32_t x[XFILT_LEN] = {0}; // Window size == 400 for searchback and accounting for group delay
int32_t y[YFILT_LEN] = {0};
int32_t z[ZFILT_LEN] = {0};

// R-Peak Detection Algorithm variables
bool NewSlopeRise = false;
bool OldSlopeRise = false;

// Variables for INIT_STATE
int32_t max_sample = 0;
int32_t avg_sample = 0;
int32_t initial_threshold = 0;

// Variables for LEARNING
struct rp_t {
    int32_t peak_val;
    uint64_t peak_time;
};
struct rp_t rp_buf[RP_LENGTH];
int32_t rr_ints[RP_LENGTH];
uint32_t num_init_peaks = 0;
uint32_t num_false_peaks = 0;
int64_t noise_estimate = 0;
int32_t npkf = 0;
int32_t spkf = 0;
int32_t peakf = 0;
uint64_t rr_low_thresh = 0;   // sample index: start of expected next-peak window
uint64_t rr_high_thresh = 0;  // sample index: end of expected next-peak window
uint64_t rr_missed_thresh = 0;

#define HRV_WIN 20
int32_t hrv_buf[HRV_WIN]; // Keep larger history here
uint32_t hrv_idx = 0;
uint8_t hrv_count = 0;


// Variables for SEARCH_PEAK
int32_t rp_value;
int32_t max_candidate;
uint64_t max_candidate_time;
int rp_det;

int detectRPeak();
void extract_features(int32_t, int32_t);
void update(int32_t);
void filter(int32_t);
void write_samples(int, int32_t, int32_t, int32_t, int);
void update_baseline(void);  // real-time: update 50-sample window and baseline_buf for current sample
void updateHRV(int32_t);

int main_rr;
uint64_t nsamp = 0;
int32_t file_sample;

struct ecg_features {
    uint32_t rr_interval;
    uint32_t r_peak_amplitude;
    int64_t baseline_amplitude;
    uint32_t heart_rate;
    uint32_t hrv;
};
struct ecg_features feature_data;

// Large buffers: store every sample's filter output and TRUE peak spikes (raw-aligned)
int32_t x_buf[BUF_SIZE];
int32_t y_buf[BUF_SIZE];
int32_t z_buf[BUF_SIZE];
int32_t peak_spike_buf[BUF_SIZE];  // 0 normally; spike value at raw sample index where R-peak actually occurred
int64_t last_detected_peak_raw_index = -1;  // Set by detectRPeak: raw sample index of last detected peak (for spike buffer)
#define PEAK_SPIKE_ACCEPTED  2000000  // amplitude in peak_spike_buf for detected R-peaks (SEARCH_PEAK)
#define PEAK_SPIKE_REJECTED  500000   // amplitude for rejected (e.g. too-early) candidates
#define PEAK_SPIKE_INIT      1000000  // amplitude for peaks detected during LEARNING (differentiate by phase)
// Phase/window for step plot: 0=INIT, 1=LEARNING, 2=SEARCH_PEAK (outside RR window), 3=SEARCH_PEAK (inside rr_low..rr_high), 4=baseline averaging window
#define PHASE_BASELINE_WINDOW  (4*1000000)
int32_t phase_buf[BUF_SIZE];
int32_t baseline_buf[BUF_SIZE];
int64_t baseline_derivative_buf[BUF_SIZE];
int32_t baseline_win[BASELINE_WINDOW];
int n_baseline = 0;        // samples collected in current block (0..BASELINE_WINDOW)
int64_t sum_baseline = 0; // sum for current block only

// Baseline stability: if derivative^2 exceeds this, freeze thresholds (don't let garbage corrupt tracking)
// Tune this value based on what you see in plots — start generous, tighten later
#define BASELINE_UNSTABLE_THRESH  500000000LL  // bl_diff^2 threshold (adjust per signal scale)
bool baseline_unstable = false;

int main(){ // Driver function
    std::ifstream data_file("peak_detector_data_good.csv");

    if(!data_file.is_open()){
        std::cerr << "Error opening data file!" << std::endl;
        return -1;
    }

    for (int i = 0; i < BUF_SIZE; i++) {
        x_buf[i] = 0;
        y_buf[i] = 0;
        z_buf[i] = 0;
        peak_spike_buf[i] = 0; // Tracks peaks in program
        phase_buf[i] = 0;      // Tracks phase of program
        baseline_buf[i] = 0;   // Tracks changes in baseline of program
        baseline_derivative_buf[i] = 0;   // Tracks changes in baseline derivative of program
    }

    while(data_file >> file_sample){ // get next sample
        update(file_sample); // Call update function that handles everything, mimics real-time processing
    }

    uint64_t N = (nsamp < (uint64_t)BUF_SIZE) ? nsamp : (uint64_t)BUF_SIZE;
    // Write full filter-output and TRUE peak spike buffers to CSV for analysis
    std::ofstream buf_file("r_peak_filter_buffers.csv");
    if (buf_file.is_open()) {
        buf_file << "sample_index,x,y,z,peak_spike,phase,baseline,baseline_derivative\n";
        for (uint64_t i = 0; i < N; i++)
            buf_file << (i+1) << "," << x_buf[i] << "," << y_buf[i] << "," << z_buf[i] << "," << peak_spike_buf[i] << "," << phase_buf[i] << "," << baseline_buf[i] << "," << baseline_derivative_buf[i] << "\n";
        buf_file.close();
        std::cout << "Wrote " << N << " samples to r_peak_filter_buffers.csv (x, y, z, peak_spike, phase, baseline, baseline_derivative). phase: 0=INIT/baseline_window 1=LEARNING 2=SEARCH_PEAK 3=in RR window (baseline window overwrites to 0). peak_spike: 0=none " << PEAK_SPIKE_INIT << "=init/learning " << PEAK_SPIKE_REJECTED << "=rejected " << PEAK_SPIKE_ACCEPTED << "=accepted. baseline: windowed mean of LPF y per non-overlapping " << BASELINE_WINDOW << "-sample block. baseline_derivative: difference between current baseline and previous baseline.\n";
    }

    return 0;
}


void filter(int32_t raw_sample){
    // 1.) Shift all buffers first
	double temp; 
    for(int i = XFILT_LEN - 1; i > 0; i--) 
        x[i] = x[i-1];
    for(int i = YFILT_LEN - 1; i > 0; i--) 
        y[i] = y[i-1];
    for(int i = ZFILT_LEN - 1; i > 0; i--){
        z[i] = z[i-1];
    }

    x[0] = raw_sample;
    temp = 1.3073*y[1]-.49184*y[2]+.046133*x[0]+.092265*x[1]+.046133*x[2];
	if (temp > 0)
		temp+=0.5;
	else
		temp-=0.5;

    y[0] = (int) temp; 

	z[0]=z[1]-(y[0]>>5)+y[16]-y[17]+(y[32]>>5);

    
}
void update_baseline(void) {
    // Windowed baseline: non-overlapping 50-sample blocks. One mean per block -> step plot.
    // A step/jump between blocks = baseline shift -> hint that data may be bad (hands shifting, touch on/off).
    // Use LPF output y[0] (not BPF z[0]) so baseline tracks DC/low-frequency level.
    static int32_t bl_prev = 0;
    int32_t cur = y[0];
    if (n_baseline < BASELINE_WINDOW) {
        baseline_win[n_baseline] = cur;
        sum_baseline += cur;
        n_baseline++;
        if (n_baseline == BASELINE_WINDOW) {
            // Block complete: one baseline value for this whole block (step; jumps = baseline shift)
            int32_t bl = (int32_t)(sum_baseline / BASELINE_WINDOW);

            int32_t bl_diff = bl - bl_prev;

            // Write to the big buffer for the entire baseline window
            uint64_t start = (nsamp >= (uint64_t)BASELINE_WINDOW) ? (nsamp - BASELINE_WINDOW) : 0;
            uint64_t end = nsamp;
            if (end > (uint64_t)BUF_SIZE) end = BUF_SIZE;
            for (uint64_t i = start; i < end; i++)
                baseline_buf[i] = bl;
            
            // Write derivative^2 to buffer for plotting
            for (uint64_t i = start; i < end; i++)
                baseline_derivative_buf[i] = abs(bl_diff);
            n_baseline = 0;
            sum_baseline = 0;
            bl_prev = bl;
        }
    }
}

void update(int32_t incoming_sample){ // Feed in one sample at a time
    // Mimics the real-time version
    filter(incoming_sample); // First filter no matter what
    nsamp++;

    // Store all filter outputs into large buffers (index = sample index 0-based)
    if (nsamp <= (uint64_t)BUF_SIZE) {
        x_buf[nsamp - 1] = x[0];
        y_buf[nsamp - 1] = y[0];
        z_buf[nsamp - 1] = z[0];
        peak_spike_buf[nsamp - 1] = 0;  // will be overwritten with spike when we detect a peak
    }

    switch(ecg_state){
        case INIT_FILTERS:
            if(nsamp >= FS){ ecg_state = RPEAK_DETECT; } // Done with filter initialization?
        break;
        
        case RPEAK_DETECT:
            last_detected_peak_raw_index = -1;
            main_rr = detectRPeak();
            if(main_rr != 0){
                std::cout << "R-Peak detected at sample " << nsamp << " (raw-aligned index " << last_detected_peak_raw_index << ") RR interval " << main_rr << " samples." << std::endl;
                // Mark TRUE peak in spike buffer at raw-aligned index (where R-peak actually occurred in raw signal)
                if (last_detected_peak_raw_index >= 0 && last_detected_peak_raw_index < BUF_SIZE)
                    peak_spike_buf[last_detected_peak_raw_index] = PEAK_SPIKE_ACCEPTED;
            }
        break;
    }

    update_baseline();  // IN real-time: update 50-sample window and write baseline for this sample

    // Step/window for plotting: 0=INIT 1=LEARNING 2=SEARCH_PEAK 3=inside rr_low to rr_high
    if (nsamp <= (uint64_t)BUF_SIZE && nsamp > 0) {
        int32_t p = (int32_t)peak_state*1000000;
        if (peak_state == SEARCH_PEAK && nsamp >= rr_low_thresh && nsamp <= rr_high_thresh)
            p = 3*1000000;
        phase_buf[nsamp - 1] = p;
    }
}

void extract_features(int32_t rr_int, int32_t true_peak_index){
    // Features to extract:
    /*
    - RR Interval (ms)
    - R-Peak Amplitude
    - Baseline Amplitude
    - Heart Rate (bpm) -> OVER BLE
    - Heart Rate Variability (ms) -> OVER BLE
    */
    // RR: same conversion as [PEAK] (samples -> ms, BPM = 60*FS/rr_int) so Feature Dump matches [PEAK] output
    feature_data.rr_interval = (uint32_t)((rr_int * 1000) / FS);           // ms
    feature_data.heart_rate  = (uint32_t)(60.0f * FS / (float)rr_int);     // BPM, same as [PEAK]
    int32_t backup_n = 20; // 100ms anchor, then average 8 samples around it for baseline value
    int32_t start_idx = true_peak_index+backup_n;
    int64_t tempsum = 0;
    for(int i = start_idx; i < start_idx+10; i++){ // Average window of 50ms after backing up 100ms from rpeak
        tempsum += (int64_t)x[i];
    }
    feature_data.baseline_amplitude = (int64_t)(tempsum/10.0f);
    feature_data.r_peak_amplitude = x[true_peak_index] - feature_data.baseline_amplitude;

    // CURSOR GENERATED DIAGNOSTICS FOR PHASE PLOT VV
    // Mark baseline averaging window in phase_buf (0 amplitude so it shows as flat band at zero in phase plot)
    for(int k = start_idx; k <= start_idx + 10; k++){
        int64_t g = (int64_t)(nsamp - 1) - k;
        if(g >= 0 && g < BUF_SIZE)
            phase_buf[g] = 0;
    }
    updateHRV(feature_data.rr_interval); // Input is rr_int in ms
    std::cout << "ECG Feature Dump" << std::endl;
    std::cout << "RR Interval: " << feature_data.rr_interval << " ms" << std::endl;
    std::cout << "Heart Rate: " << feature_data.heart_rate << " bpm" << std::endl;
    std::cout << "Baseline Amplitude: " << feature_data.baseline_amplitude << std::endl;
    std::cout << "R-Peak Amplitude: " << feature_data.r_peak_amplitude << std::endl;
    std::cout << "Heart Rate Variability: " << feature_data.hrv << " ms" << std::endl;
    std::cout << "------------------------" << std::endl;
    std::cout.flush(); // so this dump appears before [PEAK] and matches the same peak
}

void updateHRV(int32_t rr_int){
    hrv_buf[hrv_idx] = rr_int;
    hrv_idx = (hrv_idx + 1) % HRV_WIN;
    if(hrv_count < HRV_WIN){
        hrv_count++;
    }
    if(hrv_count < 2){
        return;
    }
    int64_t sum_diffs = 0;
    uint8_t calc_count = 0;
    for(int i = 0; i < hrv_count-1; i++){
        int curr_idx = (hrv_idx - 1 - i + HRV_WIN) % HRV_WIN;
        int prev_idx = (hrv_idx - 2 - i + HRV_WIN) % HRV_WIN;
        int32_t diff = hrv_buf[curr_idx] - hrv_buf[prev_idx];
        if(abs(diff) < 300){ // Cut out values greater than 300ms variation (prob dead...)
            sum_diffs += (int64_t)diff*diff;
            calc_count++;
        }
    }
    if(calc_count > 0){
        feature_data.hrv = sqrt((float)sum_diffs/((float)calc_count));
    } else {
        feature_data.hrv = 0;
    }
}

int detectRPeak(){
// Robust peak detection state machine
    int RR_int = 0; // Set to 0, will return this if no peak detected, otherwise will return RR interval in samples
    switch(peak_state){
        // Precondition that buffers and filters are intialized
        case INIT:
            /*  INIT STATE
                Takes 2s to calculate initial threshold for learning
            */
            if(z[0] > max_sample){ // Just finding max val here
                max_sample = z[0];
            }
            avg_sample += z[0]; // Accumulate sum for avg calculation
            if(nsamp >= 4*FS){ // Finished running initial threshold phase
                avg_sample /= 3*FS; // Average
                initial_threshold = (max_sample - avg_sample)/2 + avg_sample; 
                peak_state = LEARNING;
            }
        break;
       

        case LEARNING:
            /*  LEARNING STATE
                Takes 2 more seconds to calculate other thresholds for learning phase
            */
            if(z[0] > z[1]){
                // Have slope rise currently
                NewSlopeRise = true;
            } else {
                NewSlopeRise = false;
            }

            if(OldSlopeRise && !NewSlopeRise){  // Detected falling now from last slope detected
                if(z[1] > initial_threshold){ // Possible R-Peak detected? (1 samp in the past is peak in this case)
                    for(int i = RP_LENGTH-1; i > 0; i--){
                        rp_buf[i].peak_val = rp_buf[i-1].peak_val;
                        rp_buf[i].peak_time = rp_buf[i-1].peak_time;
                    }
                    rp_buf[0].peak_val = z[1];
                    rp_buf[0].peak_time = nsamp-1;
                    num_init_peaks++;
                    // Mark init/learning peak in buffer (raw-aligned index) so you can differentiate by phase
                    int64_t init_raw = (int64_t)(nsamp - 1) - PIPELINE_DELAY_SAMPLES;
                    if (init_raw >= 0 && init_raw < BUF_SIZE)
                        peak_spike_buf[init_raw] = PEAK_SPIKE_INIT;
                } else { // Didn't meet initial threshold, keep # of false peaks & running sum for noise calculation
                    noise_estimate += z[1];
                    num_false_peaks++;
                }
            }
            OldSlopeRise = NewSlopeRise;
            if(nsamp >= 5*FS + 4*FS){ // End of 2s period (we might shorten this for the bottle)
                if(num_init_peaks >= 1 && num_false_peaks >= 1){ // Need div by 0 protection
                    // Now calculate noise, signal and peak thresholds as well as rr thresholds
                    // IMPORTANT: WE WILL HAVE N-1 RR INTERVALS, NOT N
                    int temp = 0;
                    int avg_rr = 0;
                    uint32_t n_peaks = (num_init_peaks > RP_LENGTH) ? RP_LENGTH : num_init_peaks; // Cap peaks to RP_LENGTH if needed here
                    uint32_t n_intervals = n_peaks - 1; // Number of RR intervals = peaks - 1
                    for(int i = 0; i < (int)n_intervals; i++){
                        rr_ints[i] = rp_buf[i].peak_time - rp_buf[i+1].peak_time;
                        temp += rp_buf[i].peak_val;
                        avg_rr += rr_ints[i];
                    }
                    temp += rp_buf[n_peaks-1].peak_val; // Add last peak val (edge case)
                    avg_rr /= n_intervals; // Average RR interval over n_intervals

                    npkf = noise_estimate/num_false_peaks;  // Use actual count (no cap here since not indexed)
                    spkf = temp/n_peaks;                    // Use capped count (only that many in rp_buf)
                    peakf = npkf + (spkf-npkf) * 0.5f;
                    rr_low_thresh = rp_buf[0].peak_time + 0.7f*avg_rr;
                    rr_high_thresh = rp_buf[0].peak_time + 1.3f*avg_rr;
                    rr_missed_thresh = rp_buf[0].peak_time + 1.6f*avg_rr;
                    std::cout << "Number of initial peaks (used: " << n_peaks << ", total: " << num_init_peaks << ")" << std::endl;
                    std::cout << "Number of false peaks: " << num_false_peaks << std::endl;
                    std::cout << "Initial threshold: " << initial_threshold << std::endl;
                    std::cout << "Finished learning phase. Using initial thresholds: " << std::endl;
                    std::cout << "Signal Peak Estimate (SPKF): " << spkf << std::endl;
                    std::cout << "Noise Peak Estimate (NPKF): " << npkf << std::endl;
                    std::cout << "Peak Detection Threshold (PEAKF): " << peakf << std::endl;
                    std::cout << "Current nsamp: " << nsamp << std::endl;
                    // BPM = 60 / (RR in seconds) = 60 * FS / RR_samples (ecg_rpeak.c: 30000/avint with avint*2 ms => 60000/(avint*2) = 30000/avint for 500 Hz; at 200 Hz: 60*200/rr = 12000/rr)
                    std::cout << "Avg BPM: " << (60.0 * FS / (float)avg_rr) << std::endl;
                    std::cout << "Most recent RR interval: " << rr_ints[0] << " and in ms: " << (rr_ints[0] / FS * 1000) << std::endl;
                    std::cout << "RR Low Threshold: " << rr_low_thresh << " and in ms: " << (rr_low_thresh / FS * 1000) << std::endl;
                    std::cout << "RR High Threshold: " << rr_high_thresh << " and in ms: " << (rr_high_thresh / FS * 1000) << std::endl;
                    std::cout << "RR Missed Threshold: " << rr_missed_thresh << " and in ms: " << (rr_missed_thresh / FS * 1000) << std::endl;
                } else {
                    // No peaks or false peaks, use safe defaults here!
                    npkf = (noise_estimate > 0 && num_false_peaks > 0) ? (noise_estimate/num_false_peaks) : 0;
                    spkf = initial_threshold;
                    peakf = npkf + (spkf-npkf) * 0.5f;
                    rr_low_thresh = nsamp + (uint64_t)(0.7*FS);
                    rr_high_thresh = nsamp + (uint64_t)(1.3*FS);
                    rr_missed_thresh = nsamp + (uint64_t)(1.6*FS);
                    std::cout << "Learning fallback: using default thresholds (num_init_peaks=" << num_init_peaks << ", num_false_peaks=" << num_false_peaks << ")" << std::endl;
                }
                peak_state = SEARCH_PEAK;
            }
        break;

        case SEARCH_PEAK:
            if(z[0] > z[1]){
                NewSlopeRise = true;
            } else {
                NewSlopeRise = false;
            }

            // Check if we missed the beat yet (impossible physiologically)
            if(nsamp >= rr_missed_thresh){
                std::cout << "Missed peak! Checking value against threshold..." << std::endl;
                for(int i = RP_LENGTH-1; i > 0; i--){
                    rp_buf[i].peak_val = rp_buf[i-1].peak_val;
                    rp_buf[i].peak_time = rp_buf[i-1].peak_time;
                    rr_ints[i] = rr_ints[i-1];
                }
                rp_buf[0].peak_val = max_candidate; // Use the new (missed peak) candidate that we tracked through noise
                rp_buf[0].peak_time = max_candidate_time;
                rr_ints[0] = rp_buf[0].peak_time - rp_buf[1].peak_time;
                RR_int = rr_ints[0];
                last_detected_peak_raw_index = (int64_t)max_candidate_time - PIPELINE_DELAY_SAMPLES;  // TRUE peak in raw signal
                uint32_t missed_offset = nsamp-max_candidate_time;

                int avg_rr = 0;
                int avg_rr_val = 0;
                for(int i = 1; i < RP_LENGTH; i++){
                    avg_rr += rr_ints[i];
                    avg_rr_val += rp_buf[i].peak_val;
                }
                avg_rr /= (RP_LENGTH - 1);    // 4 older intervals
                avg_rr_val /= (RP_LENGTH - 1);
                

                rr_low_thresh = rp_buf[0].peak_time + (uint64_t)(0.7 * avg_rr);
                rr_high_thresh = rp_buf[0].peak_time + (uint64_t)(1.3 * avg_rr);
                rr_missed_thresh = rp_buf[0].peak_time + (uint64_t)(1.6 * avg_rr);
                spkf = 0.125*avg_rr_val + 0.875*spkf;
                peakf = npkf + (spkf-npkf)*0.5f;

                extract_features(RR_int, RAW_PEAK_INDEX + missed_offset);

                std::cout << "  [MISSED] RR_int(inflated): " << rr_ints[0] << " samples (" << ((float)rr_ints[0]*1000.0f/FS) << " ms)"
                          << " | avg_rr(excl [0]): " << avg_rr << " (" << ((float)avg_rr*1000.0f/FS) << " ms, " << (60.0*FS/(float)avg_rr) << " BPM)" << std::endl;
                std::cout << "  rr_ints[]: ";
                for(int i = 0; i < RP_LENGTH; i++) std::cout << rr_ints[i] << "(" << ((float)rr_ints[i]*1000.0f/FS) << "ms) ";
                std::cout << std::endl;
                std::cout << "  Window: low=" << rr_low_thresh << " high=" << rr_high_thresh << " missed=" << rr_missed_thresh
                          << " | spkf=" << spkf << " npkf=" << npkf << " peakf=" << peakf << std::endl;

                max_candidate = -99999;
                max_candidate_time = 0;

            } else {
                // Not missed, so check for peak candidate
                if(OldSlopeRise && !NewSlopeRise){ // Detected falling edge, check if it's a peak candidate
                    if(z[1] < peakf){ // Below threshold, so noise, update values and max candidates/times
                        npkf = 0.125*z[1] + 0.875*npkf; // Update noise threshold
                        peakf = npkf + (spkf-npkf)*0.5f;
                        if(z[0] > max_candidate && (nsamp >= rr_low_thresh) && (nsamp <= rr_high_thresh)){ // Only update max candidate if it's within the expected RR interval, otherwise it could be a large noise spike
                            max_candidate = z[0];
                            max_candidate_time = nsamp;
                            //std::cout << "Updated max candidate: " << max_candidate << " at time (nsamp): " << max_candidate_time << std::endl;
                        }
                        //std::cout << "z[0]: " << z[0] << " max_candidate: " << max_candidate << " nsamp: " << nsamp << " rr_low_thresh: " << rr_low_thresh << " rr_high_thresh: " << rr_high_thresh << std::endl;
                    } else { // Else, this could be a peak, check the window/timing based on previous rpeaks
                        if(nsamp >= rr_low_thresh){ // Within expected RR interval, so good candidate
                            //std::cout << "Found peak candidate at sample " << nsamp-1 << " with z value " << z[1] << std::endl;
                            // Raw sample aligned with current z (legacy: x[Y_TO_X_DELAY+Z_TO_Y_DELAY+1], must be < XFILT_LEN)
                            rp_det = (RAW_PEAK_INDEX < XFILT_LEN) ? x[RAW_PEAK_INDEX] : x[0];
                            rp_value = z[1];
                            RR_int = nsamp - rp_buf[0].peak_time; // Calculate RR interval to return

                            int avg_rr = 0;
                            for(int i=RP_LENGTH-1; i > 0; i--){ // Shift RR intervals
                                rr_ints[i] = rr_ints[i-1];

                            }
                            rr_ints[0] = RR_int;
                            for(int i = 0; i < RP_LENGTH; i++){
                                avg_rr += rr_ints[i];
                            }
                            avg_rr /= RP_LENGTH; // Average over all 5 intervals

                            // Now update window variables (next expected peak window)
                            rr_low_thresh = nsamp + (uint64_t)(0.7 * avg_rr);
                            rr_high_thresh = nsamp + (uint64_t)(1.3 * avg_rr);
                            rr_missed_thresh = nsamp + (uint64_t)(1.6 * avg_rr);
                            spkf = 0.125*rp_value + 0.875*spkf; // Update signal peak threshold
                            peakf = npkf + (spkf-npkf)*0.5f;

                            for(int i = RP_LENGTH-1; i > 0; i--){ // Update detected peaks
                                rp_buf[i].peak_val = rp_buf[i-1].peak_val;
                                rp_buf[i].peak_time = rp_buf[i-1].peak_time;
                            }
                            rp_buf[0].peak_val = rp_value;
                            rp_buf[0].peak_time = nsamp;
                            last_detected_peak_raw_index = (int64_t)nsamp - PIPELINE_DELAY_SAMPLES;  // TRUE peak in raw signal huge buffer
                            // Clear max candidate for next round
                            max_candidate = -99999;
                            max_candidate_time = 0;

                            // Finally, extract features
                            extract_features(RR_int, RAW_PEAK_INDEX);

                            std::cout << "  [PEAK] RR_int: " << RR_int << " samples (" << ((float)RR_int*1000.0f/FS) << " ms, " << (60.0*FS/(float)RR_int) << " BPM)"
                                      << " | avg_rr: " << avg_rr << " (" << ((float)avg_rr*1000.0f/FS) << " ms, " << (60.0*FS/(float)avg_rr) << " BPM)" << std::endl;
                            std::cout << "  rr_ints[]: ";
                            for(int i = 0; i < RP_LENGTH; i++) std::cout << rr_ints[i] << "(" << ((float)rr_ints[i]*1000.0f/FS) << "ms) ";
                            std::cout << std::endl;
                            std::cout << "  Window: low=" << rr_low_thresh << " high=" << rr_high_thresh << " missed=" << rr_missed_thresh
                                      << " | spkf=" << spkf << " npkf=" << npkf << " peakf=" << peakf << std::endl;

                            /******* TODO: Implement Baseline and features, test output also */
                        } else {
                            // Too early, reject mark in buffer with lower amplitude
                            std::cout << "  [REJECTED] z=" << z[1] << " at nsamp=" << nsamp
                                      << " (too early: nsamp < rr_low=" << rr_low_thresh
                                      << ", need " << (rr_low_thresh - nsamp) << " more samples)" << std::endl;
                            int64_t rejected_raw = (int64_t)nsamp - PIPELINE_DELAY_SAMPLES;
                            if (rejected_raw >= 0 && rejected_raw < BUF_SIZE)
                                peak_spike_buf[rejected_raw] = PEAK_SPIKE_REJECTED;
                        }
                    }
                }
            }
            OldSlopeRise = NewSlopeRise;
            return RR_int;

        break;
    }
    return 0;  // INIT, LEARNING, or no peak in SEARCH_PEAK
}