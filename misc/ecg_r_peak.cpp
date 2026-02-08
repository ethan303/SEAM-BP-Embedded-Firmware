#include <iostream>
#include <fstream>
#include <string>
#include "../lib/filters/pt_bpf_200hz.h"

#define FS 200
#define MWI_LENGTH 30
#define BPF_LENGTH PT_L // 76
#define RP_LENGTH 10
#define DERIVATIVE_HISTORY 5
#define WINDOW_SIZE 400 // 2s at 200Hz

#define MWI_DELAY (MWI_LENGTH - 1) / 2
#define BPF_DELAY (BPF_LENGTH - 1) / 2
#define DERIV_DELAY (DERIVATIVE_HISTORY - 1) / 2

enum PeakState {INIT, LEARNING, SEARCH_PEAK, SEARCH_BACK};
enum ECGState {INIT_FILTERS, RPEAK_DETECT};
PeakState peak_state;
ECGState ecg_state;

// Processing buffers
int32_t raw_buf[BPF_LENGTH] = {0};
int32_t bpf_buf[BPF_LENGTH] = {0};
int32_t mwi_buf[MWI_LENGTH] = {0};
int32_t sq_buf[MWI_LENGTH] = {0};
int32_t deriv_buf[DERIVATIVE_HISTORY] = {0};

// History buffers
int32_t hist_idx = 0;
int32_t bpf_history[WINDOW_SIZE] = {0};
int32_t mwi_history[WINDOW_SIZE] = {0};
int32_t windowBuffer[WINDOW_SIZE] = {0};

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


void detectRPeak();
void update(int32_t);
void filter(int32_t);

uint64_t nsamp = 0;
int32_t file_sample;

int main(){ // Driver function
    std::ifstream data_file("ecg_test_data.csv");
    std::ofstream result_file; // Might not use this


    update(file_sample); 



    return 0;

}


void filter(int32_t raw_sample){
    // 1.) Shift all buffers first
    for(int i = BPF_LENGTH-1; i > 0; i--){
        raw_buf[i] = raw_buf[i-1];
        bpf_buf[i] = bpf_buf[i-1];
    }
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

    // Update separate, circular history buffers
    bpf_history[hist_idx] = bpf_buf[0];
    mwi_history[hist_idx] = mwi_buf[0];
    hist_idx = (hist_idx + 1) % WINDOW_SIZE;
    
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
            detectRPeak();
        break;
    }
}




void detectRPeak() {
// Robust peak detection state machine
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

            }

            if(OldSlopeRise && !NewSlopeRise){
                if(mwi_buf[1] > peakf){
                    // Might be a peak, check window for timing
                    if(nsamp >= rr_low_thresh){ // Within physiologically possible time, so peak!
                        rp_value = raw_buf[MWI_DELAY + BPF_DELAY + DERIV_DELAY + 1]; // Get actual value in raw buffer

                    }
                }
            }

        break;




        case SEARCH_PEAK:
            //First, check if you missed a peak
            if((nsamp_pt - last_rr_index) > 1.66*avg_rr_nom && num_rr >= 2){ // Where avg_rr_int is avg samples of rr_int
                peak_state = SEARCH_BACK;
                //Serial.printf("Missed peak!, entering searchback\n");
                // If missed too many times, just relearn.
                if(missed_counter >= 3){
                    missed_counter = 0;
                    peak_state = SEARCH_PEAK;
                }
                break;
            } 

            // If I didn't miss a peak, proceed search
            i_detected = (curr_integrated > threshold_i1);
            if(i_detected){
                // Integration detected above threshold, so peak found
                peak_value = curr_integrated;
                peak_index = nsamp_pt;
                peak_state = PEAK_TRACKING;
                //Serial.printf("Found peak candidate from MWI\n");
            } else {
                if(curr_integrated > missed_peak_value){
                    missed_peak_value = curr_integrated; // Relative to MWI
                    missed_peak_index = nsamp_pt;
                }
            }
        break;

        case PEAK_TRACKING:
        {
            // Currently tracking a peak
            static float peak_offset;
            if(curr_integrated >= threshold_i1){
                if(curr_integrated > peak_value){
                    peak_value = curr_integrated;
                    peak_index = nsamp_pt;
                    //Serial.printf("Updating peak at index: %d\n", peak_index);
                    //marked = 100;
                }
            } else {
                // Done tracking peak, fell below threshold_i1
                // Now validate peak against BPF to see if it is a QRS complex
                // Offsets
                int offset_max = nsamp_pt-peak_index;
                int deriv_delay = (DERIVATIVE_HISTORY - 1) / 2;
                int mwi_delay = (MWI_WINDOW_SIZE - 1) / 2;
                int total_offset = (offset_max + mwi_delay + deriv_delay);
                float curr_peak_bpf = ecg_bpf_buf[total_offset];
                //Serial.printf("Total offset for BPF: %d\n", total_offset);
                int search_window = 5; // search 5 samples each side
                int max_bpf_index = total_offset;
                //curr_peak should be max, but let's search around just to make sure
                for(uint32_t i=total_offset-search_window; i<=(total_offset+search_window); i++){
                    if(i>=0 && i<BPF_SIZE){ // ensure it's not out of bounds
                        if(fabsf(curr_peak_bpf) < ecg_bpf_buf[i]){
                            curr_peak_bpf = ecg_bpf_buf[i];
                            max_bpf_index = i;
                        }
                    }
                }
                //Serial.printf("Final bpf offset index: %d\n",  max_bpf_index);
                if(fabsf(curr_peak_bpf) >= threshold_f1){
                    // Second BPF buffer affirms QRS peak based on threshold
                    refined_peak_index = (nsamp_pt-1) - max_bpf_index; // For rr calculation
                    
                    int total_offset_slope = (offset_max + (MWI_WINDOW_SIZE-1)/2);
                    float curr_max_slope = ecg_sq_buf[total_offset_slope];
                    int search_window_slope = 10;
                    uint32_t curr_rr = refined_peak_index - last_rr_index;
                    // Find current slope
                    for(int i=total_offset_slope-search_window_slope; i<search_window_slope+total_offset_slope; i++){
                        if(i>=0 && i<74){
                            if(ecg_sq_buf[i] > curr_max_slope){
                                curr_max_slope = ecg_sq_buf[i];
                            }
                        }
                    }
                    // Now use it in detection of rejection of T-wave
                    if(curr_rr <= SOFT_RR_SAMPLES && curr_max_slope < 0.5*prev_slope){
                        // This is a T-wave
                        //Serial.printf("Beat rejected, detected as T-wave signal.\n");
                        
                        peak_state = SEARCH_PEAK;
                        return;
                    } else { // Else, cleared slope check OR not in potential T-wave period
                        // This is a peak!
                        num_rr++;
                        // Serial.printf("Found peak! at index = %d\n", refined_peak_index);
                        marked = 50;
                        
                        spki = 0.125*peak_value + 0.875*spki;
                        spkf = 0.125*curr_peak_bpf + 0.875*spkf;
                        threshold_i1 = npki + 0.25*(spki-npki);
                        threshold_i2 = threshold_i1*0.5;
                        threshold_f1 = npkf + 0.25*(spkf-npkf);
                        threshold_f2 = threshold_f1*0.5;
                        missed_peak_value = 0;
                        missed_peak_index = 0;
                        prev_slope = curr_max_slope;
                        last_rr_index = refined_peak_index;

                        // Serial.printf("Using new thresholds:\n");
                        // Serial.printf("i1 = %.2f\n", threshold_i1);
                        // Serial.printf("i2 = %.2f\n", threshold_i2);
                        // Serial.printf("f1 = %.2f\n", threshold_f1);
                        // Serial.printf("f2 = %.2f\n", threshold_f2);
                        
                        

                            
                        if(num_rr != 1){
                            if(curr_rr < avg_rr_recent*1.66){ // Normal beat
                                // Normal value, so put in recent normal buffer
                                rr_intervals_recent[rr_count_recent % RR_BUF_SIZE] = curr_rr;
                                int count = rr_count_recent < RR_BUF_SIZE ? rr_count_recent+1 : RR_BUF_SIZE;
                                uint32_t rr_sum = 0;
                                for(int i = 0; i < count; i++){
                                    rr_sum += rr_intervals_recent[i];
                                }
                                avg_rr_recent = rr_sum / count; // Update average  
                                rr_count_recent++;
                            }
                            // Store all (unconditional 8 previous beats) in nominal buffer
                            rr_intervals_nom[rr_count_nom % RR_BUF_SIZE] = (float)curr_rr;
                            int count = rr_count_nom < RR_BUF_SIZE ? rr_count_nom+1 : RR_BUF_SIZE;
                            float rr_sum = 0;
                            for(int i = 0; i < count; i++){
                                rr_sum += rr_intervals_nom[i];
                            }
                            avg_rr_nom = rr_sum / count; // Update average
                            rr_count_nom++;
                            // Extract features here
                            extractFeatures(max_bpf_index, curr_rr);
                            // Now form JSONs
                        
                        }
                        
                        peak_state = REFRACTORY; // Wait period
                    }
                } else {
                    // Else, failed BPF affirmation, so update noise
                    // Serial.printf("Failed 2nd BPF threshold, not high enough to meet threshold: %.2f\n", threshold_f1);
                    // Serial.printf("With BPF value: %.2f\n", curr_peak_bpf);
                    npki = 0.125*peak_value + 0.875*npki;
                    npkf = 0.125*abs(curr_peak_bpf) + 0.875*npkf;
                    threshold_i1 = npki + 0.25*(spki-npki);
                    threshold_i2 = threshold_i1*0.5;
                    threshold_f1 = npkf + 0.25*(spkf-npkf);
                    threshold_f2 = threshold_f1*0.5;

                    // Also maintain a missed_peak_value just in case we need it
                    if(peak_value > missed_peak_value){
                        missed_peak_value = peak_value; // Relative to MWI
                        missed_peak_index = peak_index;
                        //Serial.printf("Updating missed peak value on failed BPF threshold: %.2f, at index: %d\n", missed_peak_value, missed_peak_index);
                    }
                    peak_state = SEARCH_PEAK;
                }
                
            }
        }
        break;

        case REFRACTORY:
        {
            // Refractory wait (Not physiologically possible to have a 300 BPM...)
            if(wait_counter < MIN_RR_SAMPLES){ // 40 samples at 200Hz = 200ms
                wait_counter++;
                return;
            } else if(wait_counter == MIN_RR_SAMPLES){
                // GO TO SEARCH PEAK STATE, done with wait period
                wait_counter = 0;
                peak_state = SEARCH_PEAK;
            }
        }
        break;

        case SEARCH_BACK:
        {
            // Case if we missed a beat
            //Serial.printf("Missed peak value: %.2f\n", missed_peak_value);
            missed_counter++;
            if(missed_peak_value >= threshold_i2){ // Relaxed threshold
                // We'll call this a peak
                //Serial.printf("QRS confirmed by SEARCH_BACK, we missed potential sample\n");
                // Update integration thresholds
                spki = 0.25*missed_peak_value + 0.75*spki;
                threshold_i1 = npki + 0.25*(spki-npki);
                threshold_i2 = threshold_i1*0.5;
                
                
                int offset_missed = nsamp_pt - missed_peak_index; // How much we back up to MWI peak value
                if(offset_missed > WINDOW_SIZE * 0.8){ // Make sure it's in an acceptable range
                    //Serial.printf("SEARCH_BACK: Offset too large, %d too old, clearing\n", offset_missed);
                    missed_peak_value = 0;
                    missed_peak_index = 0;
                    peak_state = SEARCH_PEAK;
                    return;
                }
                int deriv_delay = (DERIVATIVE_HISTORY - 1) / 2;
                int mwi_delay = (MWI_WINDOW_SIZE - 1) / 2;
                int total_missed_offset = (offset_missed + mwi_delay + deriv_delay); // How much we back up to get to BPF peak index
                float curr_peak_missed_bpf = -__FLT_MAX__; // removing adding offset to buffer? Try only in window buffer
                //Serial.printf("offset_missed (index for curr_peak_missed_bpf): %d\n", total_missed_offset);
                // Missed offset above is typically larger than our filtered BPF buffer, so use window, larger buffer
                int search_window_missed = 5;
                int32_t max_bpf_missed_index = total_missed_offset;
                for(uint32_t i = total_missed_offset-search_window_missed; i < total_missed_offset+search_window_missed && i < WINDOW_SIZE; i++) {
                    int curr = (windowIndex - i - 1 + WINDOW_SIZE) % WINDOW_SIZE;
                    if(windowBuffer[curr] > curr_peak_missed_bpf) {
                        curr_peak_missed_bpf = windowBuffer[curr];
                        max_bpf_missed_index = i;
                    }
                }
                //Serial.printf("Current BPF filtered value & index (missed): %.2f, %d\n", curr_peak_missed_bpf, max_bpf_missed_index);
                if(fabsf(curr_peak_missed_bpf) >= threshold_f2){
                    // Cross check BPF value to see if above relaxed threshold
                    // Confirmed peak!
                    num_rr++;
                    //Serial.printf("CONFIRMED MISSED PEAK!\n");
                    int refined_missed_p_index = (nsamp_pt-1) - max_bpf_missed_index;
                    int curr_missed_rr = refined_missed_p_index - last_rr_index;
                    last_rr_index = refined_missed_p_index; // Update previous
                    //Serial.printf("Current missed RR interval: %.2f BPM\n", (60.0f/((curr_missed_rr*5.0f)/1000.0f)));

                    missed_peak_value = 0;
                    missed_peak_index = 0; // maybe this is right?
                    if(num_rr != 1){
                        if(curr_missed_rr < avg_rr_recent*1.66){ // Normal beat
                            // Normal value, so put in recent normal buffer
                            rr_intervals_recent[rr_count_recent % RR_BUF_SIZE] = curr_missed_rr;
                            int count = rr_count_recent < RR_BUF_SIZE ? rr_count_recent+1 : RR_BUF_SIZE;
                            uint32_t rr_sum = 0;
                            for(int i = 0; i < count; i++){
                                rr_sum += rr_intervals_recent[i];
                            }
                            avg_rr_recent = rr_sum / count; // Update average
                            rr_count_recent++;
                        } 
                        // Store all (unconditional 8 previous beats) in nominal buffer
                        rr_intervals_nom[rr_count_nom % RR_BUF_SIZE] = curr_missed_rr;
                        int count = rr_count_nom < RR_BUF_SIZE ? rr_count_nom+1 : RR_BUF_SIZE;
                        uint32_t rr_sum = 0;
                        for(int i = 0; i < count; i++){
                            rr_sum += rr_intervals_nom[i];
                        }
                        avg_rr_nom = rr_sum / count; // Update average
                        rr_count_nom++;

                        // Extract features
                        // Signal here to wait a bit longer for ML data 125 samples after to be populated
                        extractFeatures(max_bpf_missed_index, curr_missed_rr);
                    }
                } else {
                    //Serial.printf("BPF threshold for missed peak wasn't high enough\n");
                    last_rr_index += avg_rr_nom;
                    missed_peak_value = 0;
                    missed_peak_index = 0;
                    missed_counter = 0;
                }

            } else {
                // Missed peak wasn't high enough for MWI threshold
                //Serial.printf("MWI threshold for missed peak wasn't high enough\n");
                last_rr_index += avg_rr_nom;
                missed_peak_value = 0;
                missed_peak_index = 0;
                missed_counter = 0;
            }
            peak_state = SEARCH_PEAK; 
            break;
        }
    }  

}