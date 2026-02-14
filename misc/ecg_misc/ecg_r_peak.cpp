#include <iostream>
#include <fstream>
#include <string>
#include <cstdint>
// #include "../lib/filters/pt_bpf_200hz.h"

#define FS 200
#define MWI_LENGTH 30
#define XFILT_LEN 25
#define YFILT_LEN 50
#define ZFILT_LEN 2
#define RP_LENGTH 5
#define DERIVATIVE_HISTORY 5
#define WINDOW_SIZE 400 // 2s at 200Hz

const int Z_TO_Y_DELAY = 16; // Since z computation uses y[16], half of filter
const int Y_TO_X_DELAY = 3; //  Since x computation uses y[3], half of filter
const int RAW_PEAK_INDEX = Z_TO_Y_DELAY + Y_TO_X_DELAY + 1;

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
int32_t rr_low_thresh = 0;
int32_t rr_high_thresh = 0;
int32_t rr_missed_thresh = 0;


// Variables for SEARCH_PEAK
int32_t rp_value;
int32_t max_candidate;
uint64_t max_candidate_time;
int rp_det;

int detectRPeak();
void update(int32_t);
void filter(int32_t);
void write_samples(int, int32_t, int32_t, int32_t, int);

int main_rr;
uint64_t nsamp = 0;
int32_t file_sample;
std::ofstream result_file("r_peak_offline_results.csv"); // For testing, write results to a CSV file
bool result_file_opened = false;

int main(){ // Driver function
    std::ifstream data_file("peak_detector_test_hands_cutoff.csv");

    if(!data_file.is_open()){
        std::cerr << "Error opening data file!" << std::endl;
        return -1;
    }
    result_file_opened = result_file.is_open();
    if(!result_file_opened){
        std::cerr << "Error opening result file!" << std::endl;
        return -1;
    }

    result_file << "Sample,x,y,z,Peak Detected\n"; // Header for results file

    while(data_file >> file_sample){ // get next sample
        update(file_sample); // Call update function that handles everything, mimics real-time processing

        // For testing, we can write out the MWI and whether a peak was detected at each sample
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

void update(int32_t incoming_sample){ // Feed in one sample at a time
    // Mimics the real-time version
    filter(incoming_sample); // First filter no matter what
    nsamp++;

    switch(ecg_state){
        case INIT_FILTERS:
            if(nsamp >= FS){ ecg_state = RPEAK_DETECT; } // Done with filter initialization?
        break;
        
        case RPEAK_DETECT:
             main_rr = detectRPeak();
            if(main_rr != 0){
                std::cout << "R-Peak detected at sample " << nsamp << " with RR interval of " << main_rr << " samples." << std::endl;
            }
        break;
    }

    // Always write out the samples for testing purposes, mimicking real-time output
    write_samples(nsamp, x[0], y[0], z[0], main_rr != 0 ? 500 : 0);
}

void write_samples(int sample_num, int32_t x, int32_t y, int32_t z, int peak_detected){
    // For testing, write out the raw, bpf, mwi and whether a peak was detected at each sample
    // This mimics what we would send over serial in real-time
    if(!result_file_opened) return; // Check if file is open before writing
    result_file << sample_num << "," << x << "," << y << "," << z << "," << peak_detected << "\n";

}


int detectRPeak() {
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
            if(nsamp >= 3*FS){ // Finished running initial threshold phase
                avg_sample /= 2*FS; // Average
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
                } else { // Didn't meet initial threshold, keep # of false peaks & running sum for noise calculation
                    noise_estimate += z[1];
                    num_false_peaks++;
                }
            }
            OldSlopeRise = NewSlopeRise;
            if(nsamp >= 2*FS + 3*FS){ // End of 2s period (we might shorten this for the bottle)
                if(num_init_peaks >= 1 && num_false_peaks >= 1){ // Need div by 0 protection
                // Now calculate noise, signal and peak thresholds as well as rr thresholds
                int temp = 0;
                // rp_buf only holds the last RP_LENGTH peaks (we shift on each new peak), so cap to avoid reading past the buffer
                uint32_t n_peaks = (num_init_peaks > RP_LENGTH) ? RP_LENGTH : num_init_peaks;
                for(int i = 0; i < (int)n_peaks-1; i++){
                    rr_ints[i] = rp_buf[i].peak_time - rp_buf[i+1].peak_time;
                    temp += rp_buf[i].peak_val;
                }
                temp += rp_buf[n_peaks-1].peak_val; // Add edge case to avoid another loop

                npkf = noise_estimate/num_false_peaks;  // Use actual count (no cap)
                spkf = temp/n_peaks;                    // Use capped count (only that many in rp_buf)
                peakf = npkf + (spkf-npkf) * 0.5f;      // use midpoint between them for now
                rr_low_thresh = rp_buf[0].peak_time + 0.7f*rr_ints[0];
                rr_high_thresh = rp_buf[0].peak_time + 1.3f*rr_ints[0];
                rr_missed_thresh = rp_buf[0].peak_time + 1.6f*rr_ints[0];
                std::cout << "Number of initial peaks (used: " << n_peaks << ", total: " << num_init_peaks << ")" << std::endl;
                std::cout << "Number of false peaks: " << num_false_peaks << std::endl;
                std::cout << "Initial threshold: " << initial_threshold << std::endl;
                std::cout << "Finished learning phase. Using initial thresholds: " << std::endl;
                std::cout << "Signal Peak Estimate (SPKF): " << spkf << std::endl;
                std::cout << "Noise Peak Estimate (NPKF): " << npkf << std::endl;
                std::cout << "Peak Detection Threshold (PEAKF): " << peakf << std::endl;
                std::cout << "RR Low Threshold: " << rr_low_thresh << std::endl;
                std::cout << "RR High Threshold: " << rr_high_thresh << std::endl;
                std::cout << "RR Missed Threshold: " << rr_missed_thresh << std::endl;
                } else {
                    // No peaks or false peaks, use safe defaults here!
                    npkf = (noise_estimate > 0 && num_false_peaks > 0) ? (noise_estimate/num_false_peaks) : 0;
                    spkf = initial_threshold;
                    peakf = npkf + (spkf-npkf) * 0.5f;
                    rr_low_thresh = (uint64_t)nsamp + (uint64_t)(0.7*FS);
                    rr_high_thresh = (uint64_t)nsamp + (uint64_t)(1.3*FS);
                    rr_missed_thresh = (uint64_t)nsamp + (uint64_t)(1.6*FS);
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
                std::cout << "Missed peak! Checking MWI value against threshold..." << std::endl;
                for(int i = RP_LENGTH-1; i > 0; i--){
                    rp_buf[i].peak_val = rp_buf[i-1].peak_val;
                    rp_buf[i].peak_time = rp_buf[i-1].peak_time;
                    rr_ints[i] = rr_ints[i-1];
                }
                rp_buf[0].peak_val = max_candidate; // Use the new (missed peak) candidate that we tracked through noise
                rp_buf[0].peak_time = max_candidate_time;
                rr_ints[0] = rp_buf[0].peak_time - rp_buf[1].peak_time;

                int avg_rr = 0;
                int avg_rr_val = 0;
                for(int i = 0; i < 5; i++){
                    avg_rr += rr_ints[i];
                    avg_rr_val += rp_buf[i].peak_val;
                }
                avg_rr /= 4;
                avg_rr_val /= 4;

                rr_low_thresh = rp_buf[0].peak_time + 0.7*avg_rr; // time thresholds (sample index)
                rr_high_thresh = rp_buf[0].peak_time + 1.3*avg_rr;
                rr_missed_thresh = rp_buf[0].peak_time + 1.6*avg_rr;
                spkf = 0.125*avg_rr_val + 0.875*spkf;
                peakf = npkf + (spkf-npkf)*0.5f;
                max_candidate = -99999;
                max_candidate_time = 0;

            } else {
                // Not missed, so check for peak candidate
                if(OldSlopeRise && !NewSlopeRise){ // Detected falling edge, check if it's a peak candidate
                    if(z[1] < peakf){ // Below threshold, so noise, update values and max candidates/times
                        npkf = 0.125*z[1] + 0.875*npkf; // Update noise threshold
                        peakf = npkf + (spkf-npkf)*0.5f;
                        if(z[1] > max_candidate && (nsamp >= rr_low_thresh) && (nsamp <= rr_high_thresh)){ // Only update max candidate if it's within the expected RR interval, otherwise it could be a large noise spike
                            max_candidate = z[1];
                            max_candidate_time = nsamp;
                        }
                    } else { // Else, this could be a peak, check the window/timing based on previous rpeaks
                        if(nsamp >= rr_low_thresh && nsamp <= rr_high_thresh){ // Within expected RR interval, so good candidate
                            std::cout << "Found peak cansdidate at sample " << nsamp-1 << " with z value " << z[1] << std::endl;
                            // Raw sample aligned with current z (legacy: x[Y_TO_X_DELAY+Z_TO_Y_DELAY+1], must be < XFILT_LEN)
                            rp_det = (RAW_PEAK_INDEX < XFILT_LEN) ? x[RAW_PEAK_INDEX] : x[0];
                            rp_value = z[1];
                            RR_int = nsamp - rp_buf[0].peak_time; // Calculate RR interval to return

                            int avg_rr = 0;
                            for(int i=RP_LENGTH-1; i > 0; i--){ // Update RR intervals
                                rr_ints[i] = rr_ints[i-1];
                                avg_rr += rr_ints[i];
                            }
                            rr_ints[0] = RR_int;
                            avg_rr += RR_int;
                            avg_rr /= 4; // Average RR interval over last 4 intervals

                            // Now update window variables
                            rr_low_thresh = nsamp + 0.7*avg_rr;
                            rr_high_thresh = nsamp + 1.3*avg_rr;
                            rr_missed_thresh = nsamp + 1.6*avg_rr;
                            spkf = 0.125*rp_value + 0.875*spkf; // Update signal peak threshold
                            peakf = npkf + (spkf-npkf)*0.5f;

                            for(int i = RP_LENGTH-1; i > 0; i--){ // Update detected peaks
                                rp_buf[i].peak_val = rp_buf[i-1].peak_val;
                                rp_buf[i].peak_time = rp_buf[i-1].peak_time;
                            }
                            rp_buf[0].peak_val = rp_value;
                            rp_buf[0].peak_time = nsamp;
                            // Clear max candidate for next round
                            max_candidate = -99999;
                            max_candidate_time = 0;
                            peak_state = SEARCH_PEAK; // Stay in search peak state, will update thresholds and check for T-wave in next state


                            /******* TODO: Implement Baseline and features, test output also */
                        } else {
                            // Too early, reject
                            std::cout << "Rejected peak (too early)" << std::endl;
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