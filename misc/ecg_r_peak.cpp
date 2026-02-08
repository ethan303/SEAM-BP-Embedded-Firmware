#include <iostream>
#include <fstream>
#include <string>
#include "../lib/filters/pt_bpf_200hz.h"

#define FS 200
#define MWI_LENGTH 30
#define BPF_LENGTH PT_L // 76
#define RP_LENGTH 5
#define DERIVATIVE_HISTORY 5
#define WINDOW_SIZE 400 // 2s at 200Hz

const int BPF_DELAY = (BPF_LENGTH - 1) / 2;
const int MWI_DELAY = (MWI_LENGTH - 1) / 2;
const int DERIV_DELAY = (DERIVATIVE_HISTORY - 1) / 2;
const int TOTAL_DELAY = BPF_DELAY + DERIV_DELAY + MWI_DELAY; // Total processing delay from raw sample to MWI output

enum PeakState {INIT, LEARNING, SEARCH_PEAK, SEARCH_BACK};
enum ECGState {INIT_FILTERS, RPEAK_DETECT};
PeakState peak_state;
ECGState ecg_state;

// Processing buffers
int32_t raw_buf[WINDOW_SIZE] = {0}; // Window size == 400 for searchback and accounting for group delay
int32_t bpf_buf[BPF_LENGTH] = {0};
int32_t mwi_buf[MWI_LENGTH] = {0};
int32_t sq_buf[MWI_LENGTH] = {0};
int32_t deriv_buf[DERIVATIVE_HISTORY] = {0};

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
    std::ifstream data_file("peak_detector_test_cutoff.csv");

    if(!data_file.is_open()){
        std::cerr << "Error opening data file!" << std::endl;
        return -1;
    }
    result_file_opened = result_file.is_open();
    if(!result_file_opened){
        std::cerr << "Error opening result file!" << std::endl;
        return -1;
    }

    result_file << "Sample,BPF,MWI,Peak Detected\n"; // Header for results file

    while(data_file >> file_sample){ // get next sample
        update(file_sample); // Call update function that handles everything, mimics real-time processing

        // For testing, we can write out the MWI and whether a peak was detected at each sample
    }


    return 0;

}


void filter(int32_t raw_sample){
    // 1.) Shift all buffers first
    for(int i = BPF_LENGTH-1; i > 0; i--) bpf_buf[i] = bpf_buf[i-1];
    
    for(int i = WINDOW_SIZE-1; i > 0; i--) raw_buf[i] = raw_buf[i-1];

    for(int i = MWI_LENGTH - 1; i > 0; i--){
        mwi_buf[i] = mwi_buf[i-1];
        sq_buf[i] = sq_buf[i-1];
    }
    for (int i = DERIVATIVE_HISTORY - 1; i > 0; i--) {
        deriv_buf[i] = deriv_buf[i - 1];
    }

    raw_buf[0] = raw_sample;

    // 2.) Perform BPF (already shifted)
    float temp_bpf = 0;
    for(int i = 0; i < BPF_LENGTH; i++){
        temp_bpf += PT_BPF[i] * raw_buf[i]; // pt sample is downsamp_200led to 200Hz
    }
    bpf_buf[0] = (int32_t)temp_bpf;

    // 3.) Perform 5-point derivative (causal version)
    deriv_buf[0] = bpf_buf[0];
    float deriv = (-deriv_buf[4] - 2.0f * deriv_buf[3] + 2.0f * deriv_buf[1] + deriv_buf[0]) / (8.0f);

    // 4.) Square derivative
    sq_buf[0] = deriv * deriv;

    // 5.) Compute MWI
    int64_t temp_mwi = 0;
    for(int i = 0; i < MWI_LENGTH; i++){
        temp_mwi += sq_buf[i];
    }
    mwi_buf[0] = (int32_t)(temp_mwi / MWI_LENGTH);

    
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
                //std::cout << "R-Peak detected at sample " << nsamp << " with RR interval of " << main_rr << " samples." << std::endl;
            }
        break;
    }

    // Always write out the samples for testing purposes, mimicking real-time output
    write_samples(nsamp, raw_buf[0], bpf_buf[0], mwi_buf[0], main_rr != 0 ? 500 : 0);
}

void write_samples(int sample_num, int32_t raw, int32_t bpf, int32_t mwi, int peak_detected){
    // For testing, write out the raw, bpf, mwi and whether a peak was detected at each sample
    // This mimics what we would send over serial in real-time
    if(!result_file_opened) return; // Check if file is open before writing
    result_file << sample_num << "," << raw << "," << bpf << "," << mwi << "," << peak_detected << "\n";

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
            if(mwi_buf[0] > max_sample){ // Just finding max val here
                max_sample = mwi_buf[0];
            }
            avg_sample += mwi_buf[0]; // Accumulate sum for avg calculation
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
            if(mwi_buf[0] > mwi_buf[1]){
                // Have slope rise currently
                NewSlopeRise = true;
            } else {
                NewSlopeRise = false;
            }

            if(OldSlopeRise && !NewSlopeRise){  // Detected falling now from last slope detected
                if(mwi_buf[1] > initial_threshold){ // Possible R-Peak detected? (1 samp in the past is peak in this case)
                    for(int i = RP_LENGTH-1; i > 0; i--){
                        rp_buf[i].peak_val = rp_buf[i-1].peak_val;
                        rp_buf[i].peak_time = rp_buf[i-1].peak_time;
                    }
                    rp_buf[0].peak_val = mwi_buf[1];
                    rp_buf[0].peak_time = nsamp-1;
                    num_init_peaks++;
                } else { // Didn't meet initial threshold, keep # of false peaks & running sum for noise calculation
                    noise_estimate += mwi_buf[1];
                    num_false_peaks++;
                }
            }
            OldSlopeRise = NewSlopeRise;
            if(nsamp >= 5*FS + 3*FS){ // End of 5s period (we might shorten this for the bottle)
                // Now calculate noise, signal and peak thresholds as well as rr thresholds
                int temp = 0;
                for(int i = 0; i < num_init_peaks-1; i++){
                    rr_ints[i] = rp_buf[i].peak_time - rp_buf[i+1].peak_time;
                    temp += rp_buf[i].peak_val;
                }
                temp += rp_buf[num_init_peaks-1].peak_val; // Add edge case to avoid another loop

                npkf = noise_estimate/num_false_peaks;  // Calculate noise threshold over init period
                spkf = temp/num_init_peaks;             // Calculate signal threshold over init period
                peakf = npkf + (spkf-npkf) * 0.5f;      // use midpoint between them for now
                rr_low_thresh = rp_buf[0].peak_time + 0.7f*rr_ints[0];
                rr_high_thresh = rp_buf[0].peak_time + 1.3f*rr_ints[0];
                rr_missed_thresh = rp_buf[0].peak_time + 1.6f*rr_ints[0];
                std::cout << "Finished learning phase. Using initial thresholds: " << std::endl;
                std::cout << "Signal Peak Estimate (SPKF): " << spkf << std::endl;
                std::cout << "Noise Peak Estimate (NPKF): " << npkf << std::endl;
                std::cout << "Peak Detection Threshold (PEAKF): " << peakf << std::endl;
                std::cout << "RR Low Threshold: " << rr_low_thresh << std::endl;
                std::cout << "RR High Threshold: " << rr_high_thresh << std::endl;
                std::cout << "RR Missed Threshold: " << rr_missed_thresh << std::endl;
                peak_state = SEARCH_PEAK; 
            }
        break;

        case SEARCH_PEAK:
            if(mwi_buf[0] > mwi_buf[1]){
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

                rr_low_thresh = rp_buf[0].peak_val + 0.7*avg_rr; // Based on last 4 RR intervals, set new thresholds
                rr_high_thresh = rp_buf[0].peak_val + 1.3*avg_rr;
                rr_missed_thresh = rp_buf[0].peak_val + 1.6*avg_rr;
                spkf = 0.125*avg_rr_val + 0.875*spkf;
                peakf = npkf + (spkf-npkf)*0.5f;
                max_candidate = -99999;
                max_candidate_time = 0;

            } else {
                // Not missed, so check for peak candidate
                if(OldSlopeRise && !NewSlopeRise){ // Detected falling edge, check if it's a peak candidate
                    if(mwi_buf[1] < peakf){ // Below threshold, so noise, update values and max candidates/times
                        npkf = 0.125*mwi_buf[1] + 0.875*npkf; // Update noise threshold
                        peakf = npkf + (spkf-npkf)*0.5f;
                        if(mwi_buf[1] > max_candidate && (nsamp >= rr_low_thresh) && (nsamp <= rr_high_thresh)){ // Only update max candidate if it's within the expected RR interval, otherwise it could be a large noise spike
                            max_candidate = mwi_buf[1];
                            max_candidate_time = nsamp;
                        }
                    } else { // Else, this could be a peak, check the window/timing based on previous rpeaks
                        if(nsamp >= rr_low_thresh && nsamp <= rr_high_thresh){ // Within expected RR interval, so good candidate
                            std::cout << "Found peak candidate at sample " << nsamp-1 << " with MWI value " << mwi_buf[1] << std::endl;
                            rp_det = raw_buf[BPF_DELAY + DERIV_DELAY + MWI_DELAY]; // Get the corresponding raw value for the detected peak
                            rp_value = mwi_buf[1];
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
}