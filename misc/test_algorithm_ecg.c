#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <time.h>
#include <wfdb/wfdb.h>
#include "pt_bpf_15hz.h" // Include BPF for PT algorithm
#include "ecg_lpf.h"

#define SEAMBP
#define BL_WIN 128
#define NUM_SAMPLES 2000
#define WRITE_RAW 0
#define ECG_DERIVATIVE_THRESHOLD -2000
#define WFDB 0
#define WINDOW_SIZE 250
#define RR_BUF_SIZE 8
#define SOFT_RR_SAMPLES 72 // 360 samples @ 200Hz
#define INITIAL_AVG 200 // 60bpm avg starting value

// Pan-Tompkins Parameters
#define DERIVATIVE_HISTORY 5
#define MWI_WINDOW_SIZE 30  // 150ms @ 200Hz
#define MIN_RR_SAMPLES 40   // 200ms @ 200Hz
#define MAX_RR_SAMPLES 200  // 1000ms @ 200Hz
#define INIT_SAMPLES 400    // Samples to initialize thresholds
#define fs 200              // Sampling frequency in Hz
#define fsInterval (1000.0f / fs)  // Sampling interval in ms

int bl_window = BL_WIN;
float H[18] = { // 5th order High-Pass IIR filter (3 biquads)
    1,	-2,	1,	1,	-0.266265743403435,	0.533363303784000,
    1,	-2, 1,	1,	-0.193293977521024,	0.113135652317501,
    1,	-1,	0,	1,	-0.0874886635259240,	0
};
struct ecg_features {
    float rr_interval;
    uint32_t r_peak_time;
    uint32_t r_peak_amplitude;
    uint32_t bl_amplitude;
    uint32_t j_point_amplitude;
};

int ecg_raw_buf[74]; // Value of max filter as size (PT_L)
int ecg_deriv_buf[2];
float ecg_lpf_buf[BL];
float ecg_hpf_buf[3];
float ecg_bpf_buf[PT_L];
float hpf_s1[3];
float hpf_s2[3];
float hpf_s3[3];
struct ecg_features ecg_params;
bool first_peak_ecg = true;
int raw_sample;
float ecg_lpf_large[2200]; // For writing to CSV
float ecg_hpf_large[2200];
float ecg_bpf_large[2200];
int32_t features_large[2200]; // Outputs spikes for view of algorithm
float threshold1_large[2200];
float threshold2_large[2200];
float window[250];
float bl_array[BL_WIN];
int nsamp = 0;
int windowIndex = 0;
float integrated;
float prev_slope = 0;


// For processing and baseline removal
float baseline = 0;
float bl_sum = 0;
int curr_peak_index;
int last_peak_index;
int curr_max_deriv;
int baseline_count;
int pw = 0;
int n = 0;

// Pan-Tompkins buffers
float bp_buf[3];              // Bandpass filtered signal (using LPF output)
float deriv_buf_pt[DERIVATIVE_HISTORY];  // Derivative filter history
float squared_buf[3];         // Squared signal
float mwi_buf[MWI_WINDOW_SIZE]; // Moving window integration buffer
float ecg_sq_buf[WINDOW_SIZE]; // Make same size as BPF buffer size
uint16_t mwi_index = 0;
float mwi_sum = 0;
float deriv_pt = 0;

// Pan-Tompkins state variables
bool heartbeat = false;

// Adaptive thresholds
float signal_peak = 0;
float noise_peak = 0;
float threshold_i1 = 0;
float threshold_i2 = 0;
float threshold_f1 = 0;
float threshold_f2 = 0;
float max_int;
float max_bpf;
float spki;
float npki;
float spkf;
float npkf;
int wait_counter = 0;
bool refrac_period = false;
int num_rr = 0;


// Peak detection
bool peak_found = false;
uint32_t peak_index = 0;
float peak_value = 0;
float prev_integrated = 0;  // Track previous integrated value to detect peak completion
uint32_t last_rr_index = 0;
float missed_peak_value = 0;
int missed_peak_index = 0;

// RR interval history
float rr_intervals_recent[8];
float rr_intervals_nom[8];
uint8_t rr_index = 0;
uint8_t rr_count_nom = 0;
uint8_t rr_count_recent = 0;
float avg_rr_nom = INITIAL_AVG;
float avg_rr_recent = INITIAL_AVG;

// Pan-Tompkins output arrays for CSV
float pan_derivative_large[2200];  // Will be set in processECG
float pan_squared_large[2200];
float pan_integrated_large[2200];

enum pt_state {LEARNING_P1, SEARCH_PEAK, PEAK_TRACKING, REFRACTORY, SEARCH_BACK};
enum pt_state peak_detection_state;
FILE *fptrRawIn;
// FILE *fptrRawOut; may not use this for now
FILE *fptrFiltOut;
FILE *fptrDerivOut;
FILE *fptrFeatureOut;

void filter();
void writeToCSV();
void findBaseline();
void processECG();
void dumpECGFeatures();
void initFilters();

// Pan-Tompkins functions
float panTompkinsDerivative();
float computeMWI(float squared_value);
void updatePTThresholds(float peak_value, bool is_signal_peak);
void updateRRHistory(uint32_t current_index);

WFDB_Siginfo siginfo[2];
WFDB_Sample v[2];
int main(){
    

    // Init filter buffers (and normal buffers) to 0
    initFilters();
    
    
    #if WFDB
    printf("Filtering and processing WFDB data...");
    int nsig;
    char* record = "118e00";
    nsig = isigopen(record, siginfo, 2);
    if(nsig < 1) {
        printf("Error opening record\n");
        return 1;
    }
    printf("Opened %d signals from record %s\n", nsig, record);
    printf("Sampling frequency: %.2f\n", sampfreq(record));
    for(int i=0; i<NUM_SAMPLES; i++){
        getvec(v);
        n++;
        raw_sample = v[0]; // Simulate real-time (getting sample from sensor)
        findBaseline(); // Find baseline every iteration
        current_samp -= baseline;
        
        filter();

        // Storing into big arrays for plotting
        lpf_filtered_data[i] = ecg_lpf_buf[0]; // Newest into filtered_data
        hpf_filtered_data[i] = ecg_hpf_buf[0];
        ecg_derivatives[i] = ecg_deriv_buf[0];
        processECG();
        
    }
    #else
        // Reading from CSV from sensor
        printf("Filtering and processing data from sensor CSV...\n");
        fptrRawIn = fopen("ecg_data/ecg_raw_200hz_data.csv", "r");
        if(!fptrRawIn){
            printf("Error reading sensor CSV file\n");
            return 1;
        }
        while(fscanf(fptrRawIn, "%d", &raw_sample) != EOF){ // fscanf scans current value in file to variable ref
            //printf("Current sample: %d\n", raw_sample);
            nsamp++; // Increment samples (will be used for indexing in large buffers)
            n++;
            findBaseline();
            raw_sample -= baseline; // Remove baseline
            filter();
            // Write out to large buffers for visualization
            ecg_lpf_large[nsamp-1] = ecg_lpf_buf[0]; // Newest into filtered_data
            ecg_hpf_large[nsamp-1] = ecg_hpf_buf[0];
            ecg_bpf_large[nsamp-1] = ecg_bpf_buf[0]; // Store BPF output
            processECG();
            
            // Store Pan-Tompkins signals for visualization (already computed in processECG)
            // pan_derivative_large is set in processECG()
            pan_squared_large[nsamp-1] = squared_buf[0];
            pan_integrated_large[nsamp-1] = mwi_sum / MWI_WINDOW_SIZE;
        }
        writeToCSV();
    #endif
}

void findBaseline(){
    // Assuming baseline_count points to oldest element
    static int bl_first_fill = 1;
    bl_sum -= bl_array[baseline_count]; // Subtract oldest element out
    bl_array[baseline_count] = raw_sample; // Insert new into oldest that we just subtracted
    bl_sum += bl_array[baseline_count];
    baseline_count++;
    baseline_count = baseline_count % BL_WIN;
    baseline = (bl_first_fill < BL_WIN) ? (bl_sum/bl_first_fill) : (bl_sum/BL_WIN);
    bl_first_fill++;
}

void filter(){
    float tsum1 = 0;
    float tsum2 = 0;
    
    // Shift  buffers
    for(int i=BL-1; i>0; i--){ // RAW INPUT
        ecg_raw_buf[i] = ecg_raw_buf[i-1];
    }
    ecg_raw_buf[0] = raw_sample;

    for(int k=BL-1; k>0; k--){
        ecg_lpf_buf[k] = ecg_lpf_buf[k-1];
    }
    for(int i=PT_L-1; i>0; i--){
        ecg_bpf_buf[i] = ecg_bpf_buf[i-1];
    }
    for(int i=2; i>0; i--){
        hpf_s1[i] = hpf_s1[i-1];
        hpf_s2[i] = hpf_s2[i-1];
        hpf_s3[i] = hpf_s3[i-1];
        ecg_hpf_buf[i] = ecg_hpf_buf[i-1];
    }
    
    // LPF Filter 25Hz
    for(int j=0; j<BL; j++){
        tsum1 += ecg_raw_buf[j] * B_ECG[j]; // Convolution
    }
    ecg_lpf_buf[0] = tsum1; // Load filtered sample into output history buffer

    // BPF 5-15Hz for peak detection using PT
    for(int i=0; i<PT_L; i++){
        tsum2 += ecg_raw_buf[i] * PT_BPF[i];
    }
    ecg_bpf_buf[0] = tsum2;
    // Store BPF output (will be written to array after nsamp is incremented in main loop)

    // High-Pass IIR filter (3 biquad)
    hpf_s1[0] = H[0]*ecg_raw_buf[0] + H[1]*ecg_raw_buf[1] + H[2]*ecg_raw_buf[2]- H[4]*hpf_s1[1] - H[5]*hpf_s1[2];
    hpf_s2[0] = H[6]*hpf_s1[0] + H[7]*hpf_s1[1] + H[8]*hpf_s1[2] - H[10]*hpf_s2[1] - H[11]*hpf_s2[2];
    hpf_s3[0] = H[12]*hpf_s2[0] + H[13]*hpf_s2[1] + H[14]*hpf_s2[2] - H[16]*hpf_s3[1] - H[17]*hpf_s3[2];
    ecg_hpf_buf[0] = hpf_s3[0];
    

    // Derivative filter for peak detection (Feed in BPF), returns current deriv filtered
    deriv_pt = panTompkinsDerivative();

     // Store derivative for visualization 
    if (nsamp > 0 && nsamp <= 2200) {
        pan_derivative_large[nsamp-1] = deriv_pt;
    }
    
    // *** Square current derivative value ***
    float squared = deriv_pt * deriv_pt;
    
    // *** Shift squared buffer ***
    for(int i=WINDOW_SIZE-1; i>0; i--){
        ecg_sq_buf[i] = ecg_sq_buf[i-1];
    }
    ecg_sq_buf[0] = squared;
    
    // *** Moving Window Integration ***
    mwi_sum -= mwi_buf[mwi_index];
    mwi_buf[mwi_index] = squared;
    mwi_sum += squared;
    mwi_index = (mwi_index + 1) % MWI_WINDOW_SIZE;
    integrated =  mwi_sum / MWI_WINDOW_SIZE;
    //printf("Integrated value: %.2f\n", integrated);
    // Store integrated for visualization
    if (nsamp > 0 && nsamp <= 2200) {
        pan_integrated_large[nsamp-1] = integrated;
    }

    // Window data for further feature extraction
    window[windowIndex] = ecg_bpf_buf[0];
    windowIndex = (windowIndex + 1) % WINDOW_SIZE;
}

// Pan-Tompkins: 5-point derivative filter
float panTompkinsDerivative() {
    if (nsamp < 4) return 0; // Let deriv_buf fill first
    
    // Shift derivative buffer
    for (int i = DERIVATIVE_HISTORY - 1; i > 0; i--) {
        deriv_buf_pt[i] = deriv_buf_pt[i - 1];
    }
    deriv_buf_pt[0] = ecg_bpf_buf[0];
    
    // Calculate 5-point derivative (causal version)
    float deriv = (-deriv_buf_pt[4] - 2.0f * deriv_buf_pt[3] + 2.0f * deriv_buf_pt[1] + deriv_buf_pt[0]) / (8.0f);
    return deriv;
}

void processECG(){

    // Robust peak detection state machine
    switch(peak_detection_state){
        // Precondition that buffers and filters are intialized
        case LEARNING_P1:
            // LEARNING PHASE 1 measure max values over 2s
            if(integrated > max_int){
                max_int = integrated;
            }
            if(ecg_bpf_buf[0] > max_bpf){
                max_bpf = ecg_bpf_buf[0];
            }
            if(nsamp >= INIT_SAMPLES){
                // LEARNING PHASE 2 Initialize thresholds on first few samples
                printf("max_int: %.2f\n", max_int);
                printf("max_bpf: %.2f\n", max_bpf);
                spki = 0.35f * max_int; // These are unsure values for 
                npki = 0.5f * spki;
                threshold_i1 = npki + 0.25f*(spki-npki);
                threshold_i2 = threshold_i1*0.5; // Set noise threshold as half
                spkf = 0.125f * max_bpf;
                npkf = 0.5f * spkf;
                threshold_f1 = npkf + 0.25f*(spkf-npkf);
                threshold_f2 = threshold_f1*0.5;

                // Update large bufs for visualization
                threshold1_large[nsamp-1] = threshold_i1;
                threshold2_large[nsamp-1] = threshold_f1;

                printf("Using thresholds:\n");
                printf("i1 = %.2f\n", threshold_i1);
                printf("i2 = %.2f\n", threshold_i2);
                printf("f1 = %.2f\n", threshold_f1);
                printf("f2 = %.2f\n", threshold_f2);
        
                peak_detection_state = SEARCH_PEAK;
            }
            break;

        case SEARCH_PEAK:
            //First, check if you missed a peak
            if((nsamp - last_rr_index) > 1.66*avg_rr_nom && num_rr >= 2){ // Where avg_rr_int is avg samples of rr_int
                peak_detection_state = SEARCH_BACK;
                printf("Missed peak!, entering searchback\n");
                break;
            } 

            // If I didn't miss a peak, proceed search
            bool i_detected = (integrated > threshold_i1);
            if(i_detected){
                // Integration detected above threshold, so peak found
                peak_value = integrated;
                peak_index = nsamp;
                peak_detection_state = PEAK_TRACKING;
                features_large[nsamp-1] = 5000;
                printf("Found peak candidate from MWI\n");
            } else {
                if(integrated > missed_peak_value){
                    missed_peak_value = integrated; // Relative to MWI
                    missed_peak_index = nsamp;
                }
            }
        break;

        case PEAK_TRACKING:
            // Currently tracking a peak
            static float peak_offset;
            if(integrated >= threshold_i1){
                if(integrated > peak_value){
                    peak_value = integrated;
                    peak_index = nsamp;
                    //printf("Updating peak at index: %d\n", peak_index);
                }
            } else {
                // Done tracking peak, fell below threshold_i1
                // Now validate peak against BPF to see if it is a QRS complex

                features_large[nsamp-1] = 5000; // Mark in large buf THE END
                // Offsets
                int offset_max = nsamp-peak_index;
                int deriv_delay = (DERIVATIVE_HISTORY - 1) / 2;
                int mwi_delay = (MWI_WINDOW_SIZE - 1) / 2;
                int total_offset = (offset_max + mwi_delay + deriv_delay);
                float curr_peak_bpf = ecg_bpf_buf[total_offset];
                printf("Marking current peak\n");
                printf("Total offset: %d\n", total_offset);
                
                int search_window = 30; // search 5 samples each side
                int max_bpf_index = total_offset;
                //curr_peak should be max, but let's search around just to make sure
                for(uint32_t i=total_offset-search_window; i<=(total_offset+search_window); i++){
                    if(i>=0 && i<PT_L){ // ensure it's not out of bounds
                        if(curr_peak_bpf < ecg_bpf_buf[i]){
                            curr_peak_bpf = ecg_bpf_buf[i];
                            max_bpf_index = i;
                        }
                    }
                }
                printf("Final bpf offset index: %d\n",  max_bpf_index);
                if(curr_peak_bpf >= threshold_f1){
                    // Second BPF buffer affirms QRS peak based on threshold
                    int refined_peak_index = (nsamp-1) - max_bpf_index;
                    int total_offset_slope = (offset_max + (MWI_WINDOW_SIZE-1)/2);
                    float curr_max_slope = ecg_sq_buf[total_offset_slope];
                    int search_window_slope = 10;
                    uint32_t curr_rr = refined_peak_index - last_rr_index;
                    // Find current slope
                    for(int i=total_offset_slope-search_window_slope; i<search_window_slope+total_offset_slope; i++){
                        if(i>=0 && i<WINDOW_SIZE){
                            if(ecg_sq_buf[i] > curr_max_slope){
                                curr_max_slope = ecg_sq_buf[i];
                            }
                        }
                    }
                    // Now use it in detection of rejection of T-wave
                    if(curr_rr <= SOFT_RR_SAMPLES && curr_max_slope < 0.5*prev_slope){
                        // This is a T-wave
                        printf("Beat rejected, detected as T-wave signal.\n");
                        peak_detection_state = SEARCH_PEAK;
                        return;
                    } else { // Else, cleared slope check OR not in potential T-wave period
                        // This is a peak!
                        num_rr++;
                        printf("Found peak! at index = %d\n", refined_peak_index);
                        printf("Number rr: %d\n", num_rr);
                        
                        features_large[refined_peak_index] = 20000;
                        spki = 0.125*peak_value + 0.875*spki;
                        spkf = 0.125*curr_peak_bpf + 0.875*spkf;
                        threshold_i1 = npki + 0.25*(spki-npki);
                        threshold_i2 = threshold_i1*0.5;
                        threshold_f1 = npkf + 0.25*(spkf-npkf);
                        threshold_f2 = threshold_f1*0.5;
                        threshold1_large[nsamp-1] = threshold_i1;
                        threshold2_large[nsamp-1] = threshold_f1;
                        missed_peak_value = 0;
                        missed_peak_index = 0;
                        prev_slope = curr_max_slope;
                        last_rr_index = refined_peak_index;
                        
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
                            printf("rr_intervals_nom fill value: %.2f\n", rr_intervals_nom[rr_count_nom % RR_BUF_SIZE]);
                            int count = rr_count_nom < RR_BUF_SIZE ? rr_count_nom+1 : RR_BUF_SIZE;
                            float rr_sum = 0;
                            for(int i = 0; i < count; i++){
                                rr_sum += rr_intervals_nom[i];
                            }
                            printf("rr_sum: %.2f\n", rr_sum);
                            printf("count: %d\n", count);
                            avg_rr_nom = rr_sum / count; // Update average
                            printf("New avg rr nominal on num_rr %d: %.2f\n", num_rr, avg_rr_nom);
                            rr_count_nom++;
                        }
                        
                        
                        printf("Current rr_interval: %.2f\n", (60.0f/((curr_rr*5.0f)/1000.0f))); // To get ms
                        peak_detection_state = REFRACTORY; // Wait period
                    }
                } else {
                    // Else, failed BPF affirmation, so update noise
                    printf("Failed 2nd BPF threshold, not high enough to meet threshold: %.2f\n", threshold_f1);
                    printf("With BPF value: %.2f\n", curr_peak_bpf);
                    npki = 0.125*peak_value + 0.875*npki;
                    npkf = 0.125*curr_peak_bpf + 0.875*npkf;
                    threshold_i1 = npki + 0.25*(spki-npki);
                    threshold_i2 = threshold_i1*0.5;
                    threshold_f1 = npkf + 0.25*(spkf-npkf);
                    threshold_f2 = threshold_f1*0.5;
                    threshold1_large[nsamp-1] = threshold_i1;
                    threshold2_large[nsamp-1] = threshold_f1;

                    // Also maintain a missed_peak_value just in case we need it
                    if(peak_value > missed_peak_value){
                        missed_peak_value = peak_value; // Relative to MWI
                        missed_peak_index = peak_index;
                    }
                    peak_detection_state = SEARCH_PEAK;
                }
                
            }
        break;

        case REFRACTORY:
            // Refractory wait (Not physiologically possible to have a 300 BPM...)
            if(wait_counter < MIN_RR_SAMPLES){ // 40 samples at 200Hz = 200ms
                wait_counter++;
                return;
            } else if(wait_counter == MIN_RR_SAMPLES){
                // GO TO SEARCH PEAK STATE, done with wait period
                wait_counter = 0;
                peak_detection_state = SEARCH_PEAK;
            }
        break;

        case SEARCH_BACK:
            // Case if we missed a beat
            if(missed_peak_value > threshold_i2){ // Relaxed threshold
                // We'll call this a peak
                printf("QRS confirmed by SEARCH_BACK, we missed potential sample\n");
                // Update integration thresholds
                threshold_i1 = npki + 0.25*(spki-npki);
                threshold_i2 = threshold_i1*0.5;
                spki = 0.25*missed_peak_value + 0.75*spki;
                

                // TODO: MAYBE add BPF check here too? may be more complicated
                int offset_missed = nsamp - missed_peak_index; // How much we back up to MWI peak value
                int deriv_delay = (DERIVATIVE_HISTORY - 1) / 2;
                int mwi_delay = (MWI_WINDOW_SIZE - 1) / 2;
                int total_missed_offset = (offset_missed + mwi_delay + deriv_delay); // How much we back up to get to BPF peak index
                float curr_peak_missed_bpf = ecg_bpf_buf[total_missed_offset];
                printf("Marking current missed peak\n");
                printf("Total missed offset: %d\n", total_missed_offset);
                // Missed offset above is typically larger than our filtered BPF buffer, so use window, larger buffer
                int search_window_missed = 20;
                int max_bpf_missed_index;
                for(uint32_t i = total_missed_offset-search_window_missed; i < total_missed_offset+search_window_missed && i < WINDOW_SIZE; i++) {
                    int curr = (windowIndex - i - 1 + WINDOW_SIZE) % WINDOW_SIZE;
                    if(window[curr] > curr_peak_missed_bpf) {
                        curr_peak_missed_bpf = window[curr];
                        max_bpf_missed_index = i;
                    }
                }
                printf("Current BPF filtered value & index: %.2f, %d\n", curr_peak_missed_bpf, (nsamp-1) - max_bpf_missed_index);
                if(curr_peak_missed_bpf >= threshold_f2){
                    // Cross check BPF value to see if above relaxed threshold
                    // Confirmed peak!
                    num_rr++;
                    printf("CONFIRMED MISSED PEAK!\n");
                    int refined_missed_p_index = (nsamp-1) - max_bpf_missed_index;
                    features_large[refined_missed_p_index] = 20000;
                    int curr_missed_rr = refined_missed_p_index - last_rr_index;
                    last_rr_index = missed_peak_index; // Update previous
                    missed_peak_value = 0;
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
                    }
                }
                peak_detection_state = SEARCH_PEAK;
            }
            peak_detection_state = SEARCH_PEAK;
            break;
        
        }  
    }

void writeToCSV(){
    // Write data to CSV so we can visualize it!
    fptrFiltOut = fopen("ecg_bf_filtered.csv", "w+");
    fptrFeatureOut = fopen("ecg_features.csv", "w+");
    if (!fptrFiltOut || !fptrFeatureOut) {
        printf("Error opening output files\n");
        return;
    }
    fprintf(fptrFiltOut, "Sample number, data\n");
    fprintf(fptrFeatureOut, "Sample number, spike\n");
    int i=0;
    
    // Write filtered signal
    for(int i=0; i<nsamp-1; i++){
        fprintf(fptrFiltOut, "%d, %.3f\n", i, ecg_bpf_large[i]);
    }
    printf("Wrote data to ecg_bf_filtered.csv\n");
    
    // Write R-peak features
    for(int i=0; i<nsamp-1; i++){
        fprintf(fptrFeatureOut, "%d, %d\n", i, features_large[i]);
    }
    printf("Wrote data to ecg_features.csv\n");
    
    // Write Pan-Tompkins signals for analysis
    FILE *fptrPanDeriv = fopen("ecg_pan_derivative.csv", "w+");
    FILE *fptrPanSquared = fopen("ecg_pan_squared.csv", "w+");
    FILE *fptrPanIntegrated = fopen("ecg_pan_integrated.csv", "w+");
    if (fptrPanDeriv) {
        fprintf(fptrPanDeriv, "Sample number, data\n");
        for(int i=0; i<nsamp-1; i++){
            fprintf(fptrPanDeriv, "%d, %.3f\n", i, pan_derivative_large[i]);
        }
        fclose(fptrPanDeriv);
        printf("Wrote data to ecg_pan_derivative.csv\n");
    }
    if (fptrPanSquared) {
        fprintf(fptrPanSquared, "Sample number, data\n");
        for(int i=0; i<nsamp-1; i++){
            fprintf(fptrPanSquared, "%d, %.3f\n", i, pan_squared_large[i]);
        }
        fclose(fptrPanSquared);
        printf("Wrote data to ecg_pan_squared.csv\n");
    }
    if (fptrPanIntegrated) {
        fprintf(fptrPanIntegrated, "Sample number, data\n");
        for(int i=0; i<nsamp-1; i++){
            fprintf(fptrPanIntegrated, "%d, %.3f\n", i, pan_integrated_large[i]);
        }
        fclose(fptrPanIntegrated);
        printf("Wrote data to ecg_pan_integrated.csv\n");
    }
    
    // Write threshold data
    FILE *fptrThresholds = fopen("ecg_thresholds.csv", "w+");
    if (fptrThresholds) {
        fprintf(fptrThresholds, "Sample number, threshold1, threshold2\n");
        for(int i=0; i<nsamp-1; i++){
            fprintf(fptrThresholds, "%d, %.3f, %.3f\n", i, threshold1_large[i], threshold2_large[i]);
        }
        fclose(fptrThresholds);
        printf("Wrote data to ecg_thresholds.csv\n");
    }
        
    fclose(fptrFiltOut); // Close filtered outfile
    fclose(fptrFeatureOut);
 
}

void initFilters(){
    // Initialize ecg_raw_buf for max(BL, PT_L) = 74
    for(int i=0; i<74; i++){
        ecg_raw_buf[i] = 0;
    }
    for(int i=0; i<BL; i++){
        ecg_lpf_buf[i] = 0;
    }
    for(int i=0; i<PT_L; i++){
        ecg_bpf_buf[i] = 0;
    }  
    for(int i=0; i<BL_WIN; i++){
        bl_array[i] = 0;
    }
    for(int i=0; i<3; i++){
        hpf_s1[i] = 0;
        hpf_s2[i] = 0;
        hpf_s3[i] = 0;
        bp_buf[i] = 0;
        squared_buf[i] = 0;
    }
    for(int i=0; i<DERIVATIVE_HISTORY; i++){
        deriv_buf_pt[i] = 0;
    }
    for(int i=0; i<MWI_WINDOW_SIZE; i++){
        mwi_buf[i] = 0;
    }
    for(int i=0; i<8; i++){
        rr_intervals_nom[i] = 0;
        rr_intervals_recent[i] = 0;
    }
    for(int i=0; i<2200; i++){
        pan_derivative_large[i] = 0;
        pan_squared_large[i] = 0;
        pan_integrated_large[i] = 0;
        threshold1_large[i] = 0;
        threshold2_large[i] = 0;
        features_large[i] = 0;
    }
    
    mwi_sum = 0;
    mwi_index = 0;
    rr_index = 0;
    signal_peak = 0;
    noise_peak = 0;
    threshold_i1 = 0;
    threshold_f1 = 0;
    peak_found = false;
    peak_value = 0;
    first_peak_ecg = true;
    baseline_count = 0;
    deriv_pt = 0;
    prev_integrated = 0;
}

void dumpECGFeatures(){
    printf("------------------------\n");
    printf("ECG Features currently:\n");
    printf("RR Interval - %.2f ms\n", ecg_params.rr_interval);
    printf("R Peak Time - %d\n", ecg_params.r_peak_time);
    printf("R Peak Amplitude - %d\n", ecg_params.r_peak_amplitude);
    printf("Baseline Amplitude - %d\n", ecg_params.bl_amplitude);
    printf("J Point Amplitude - %d\n", 0);
    printf("-------------------------\n");
}

