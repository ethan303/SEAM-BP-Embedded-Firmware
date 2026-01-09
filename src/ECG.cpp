#include "../lib/ECG.h"
#include <Arduino.h>
#include <HardwareSerial.h>
#include <math.h>
#define DRDY_PIN 6
#define CSB_PIN 5
#define SCK_PIN 36
#define MOSI_PIN 35
#define MISO_PIN 37
#define TEST_LED 11


ECG::ECG() {
    // Initialize Pan-Tompkins buffers
    for(int i = 0; i < BPF_SIZE; i++) { // Should be same size
        ecg_bpf_buf[i] = 0;
        ecg_sq_buf[i] = 0;
    }
    for(int i = 0; i < DERIVATIVE_HISTORY; i++) {
        deriv_buf[i] = 0;
    }
    for(int i = 0; i < MWI_WINDOW_SIZE; i++) {
        mwi_buf[i] = 0;
    }
    for(int i = 0; i < 8; i++) {
        rr_intervals_recent[i] = 0;
        rr_intervals_nom[i] = 0;
    }
}


void ECG::begin() {
    
    // ecg = new ADS1293(DRDY_PIN, CSB_PIN);
    // ecg->begin(SCK_PIN, MISO_PIN, MOSI_PIN);
    
    // ecg->applyGlobalConfig(GlobalConfig::End);
    // ecg->configureChannel1(FlexCh1Mode::Default);
    // ecg->configureChannel2(FlexCh2Mode::Default);
    // ecg->enableCommonModeDetection(CMDetMode::Enabled);
    
    // ecg->configureOscillator(OscMode::Default);

    // ecg->configureAFEShutdown(AFEShutdownMode::AFE_On);

    // ecg->setChannelGain(1, ADS1293::PgaGain::G8);
    // ecg->setChannelGain(2, ADS1293::PgaGain::G8);
    // ecg->setChannelGain(3, ADS1293::PgaGain::G8);

    // ecg->configureDRDYSource(DRDYSource::Default);
    // ecg->configureChannelConfig(ChannelConfig::Default3Lead);

    // ecg->writeRegister(Register::RLD_CN, 0x01);
    // // ecg->configureRLD(RLDMode::Default);

    // // Output Data Rate configuration (320Hz target)
    // // ODR = fs/(R1*R2*R3) R1 = 4, R2 = 5, R3 = 16
    // // SDM fs should be default (102400Hz)
    // // ecg->writeRegister(Register::R1_RATE, 0x00); // R1 = 4 (Default)
    // // ecg->writeRegister(Register::R2_RATE, 0x02); // R2 = 5
    // // ecg->writeRegister(Register::R3_RATE_CH1, 0x10); // R3 = 16
    // ecg->setSamplingRate(SamplingRate::SPS_400);


    // // Locks write access after calling start conversions, so configure sampling frequency BEFORE
    // ecg->applyGlobalConfig(GlobalConfig::Start);

    
    // // DEBUGGING ----------------------------------
    // Serial.println("ECG module initialized.");
    // // --------------------------------------------
}

void ECG::update(int32_t incomingSample) {
        rawSample = incomingSample; // Wrapper assign to class object
        fractional_ms += 2.5f;

        // If we have accumulated enough for a whole millisecond(s), move it to the main int
        if (fractional_ms >= 1.0f) {
            uint64_t whole_ms = (uint64_t)fractional_ms;
            timestamp += whole_ms;
            fractional_ms -= whole_ms;
        }
        nsamp++;
        rawSample -= 4100000;
        baselineUpdate();
        firFilter();
        
        // Base frequency of 400Hz, interpolate to 250Hz for ML
        // Ratio of 400/250 = 1.6
        if(splineInterpolator(1.6)){ // If valid sample (or time to read interpolated sample)
            // We get interpolated sample @ 250Hz
            
            mlWindow[ml_index] = ml_sample;
            ml_index = (ml_index + 1) % ML_WINDOW_SIZE;
            if(ml_index == 1249){
                // Ready to send, signal ML send
                ml_send = true;
            }
        }
        
        // Decimate for Heart Beat detection
        sum_pt += ecg_lpf_buf[0]; // Take from LPF data first @ 400Hz
        pt_count++;
        if(pt_count == 2){ // We got a 200Hz sample!
            
            pt_sample = sum_pt >> 1; // Fast division of 2 for averaging
            nsamp_pt++;
            pt_count = 0; // Reset counter
            sum_pt = 0;
            
            
            
            ptFiltering();
            detectRPeak();
            //sendSerialECG(nsamp, ecg_bpf_buf[0], mlWindow[ml_index-1], curr_integrated/100000, marked);
            
            
        } 
        //sendSerialECG(nsamp, ecg_lpf_buf[0], rawSample, curr_integrated/100000, marked);
        
        #if SENDSERIAL

            // Send filtered signal, raw signal, and integrated signal for debugging
            //sendSerialECG(nsamp, ecg_bpf_buf[0], rawSample, curr_integrated/10000, marked);
            marked = 0;
        #endif
        //Serial.printf(">ecg: %d\n", ecg_bpf_buf[0]);
    
}

void ECG::ptFiltering(){
    // Implement BPF here (HF filtering shifts raw sample)
   
    for(int i=BPF_SIZE-1; i>0; i--){ // Shift buffer
        ecg_bpf_buf[i] = ecg_bpf_buf[i - 1];
        pt_input_buf[i] = pt_input_buf[i - 1];
    }
    pt_input_buf[0] = pt_sample; // Put new sample into input buffer

    float tempsum = 0;
    for(int i=0; i<BPF_SIZE; i++){
        tempsum += PT_BPF[i] * pt_input_buf[i]; // pt sample is downsamp_200led to 200Hz
    }
    ecg_bpf_buf[0] = tempsum;
    //Serial.printf("ECG BPF BUF value: %d\n", ecg_bpf_buf[0]);

    // Derivative filter call (2)
    curr_deriv = panTompkinsDerivative();
    
    // Square derivative (3) - Circular buffer
    float squared = curr_deriv * curr_deriv;
    ecg_sq_buf[squaredIndex] =  squared;
    squaredIndex = (squaredIndex + 1) % SQUARED_SIZE;

    // Moving Window Integration (4)
    mwi_sum -= mwi_buf[mwi_index];
    mwi_buf[mwi_index] = squared;
    mwi_sum += squared;
    mwi_index = (mwi_index + 1) % MWI_WINDOW_SIZE;
    curr_integrated =  mwi_sum / MWI_WINDOW_SIZE;

    // Store in windowed buffer for feature extraction (~ 1s)
    windowBuffer[windowIndex] = ecg_bpf_buf[0]; // Put BPF in window for now
    windowIndex = (windowIndex + 1) % WINDOW_SIZE;

    windowPT[PTIndex] = pt_sample; // Raw downsampled 200Hz signal
    PTIndex = (PTIndex + 1) % WINDOW_SIZE;
}


void ECG::baselineUpdate() {
    sumBaseline += float(rawSample);
    baselineCount++;
    if (baselineCount >= baselineWindow) {
        baseline = sumBaseline / baselineWindow;
        ECG_Features.bl_amplitude = baseline;
        sumBaseline = 0;
        baselineCount = 0;
    }
}

void ECG::firFilter() {
    // shift raw history buffer
    // numCoefficients_BPF == numCoefficients_LPF
    for (int i = BPF_SIZE-1; i > 0; i--) {
        raw_buf[i] = raw_buf[i - 1];
    }
    raw_buf[0] = rawSample - baseline;


    // LPF @ 400Hz BEFORE interpolation
    for(int j=ML_L-1; j>0; j--){ // Shift LPF buffer
        ecg_lpf_buf[j] = ecg_lpf_buf[j - 1];
    }

    float tempsum = 0;
    for(int i=0; i<ML_L; i++){
        tempsum += raw_buf[i] * LPF_ML[i];
    }
    ecg_lpf_buf[0] = tempsum;


}


// Pan-Tompkins: 5-point derivative filter
float ECG::panTompkinsDerivative() {
    // Shift derivative buffer
    for (int i = DERIVATIVE_HISTORY - 1; i > 0; i--) {
        deriv_buf[i] = deriv_buf[i - 1];
    }
    deriv_buf[0] = ecg_bpf_buf[0];
    
    // Calculate 5-point derivative (causal version)
    float deriv = (-deriv_buf[4] - 2.0f * deriv_buf[3] + 2.0f * deriv_buf[1] + deriv_buf[0]) / (8.0f);
    return deriv;
}

bool ECG::splineInterpolator(float ratio){ // Desired input ratio parameter => curr/target
    static int32_t buf[4];
    static float phase = 0;
    static uint8_t filled = 0;
    // Shift buf
    buf[0] = buf[1];
    buf[1] = buf[2];
    buf[2] = buf[3];
    buf[3] = ecg_lpf_buf[0];

    if(filled < 4){
        filled++;
        return false;
    }
    phase += 1.0f; // Add phase sample count
    if(phase < ratio){ // Not time yet
        return false;
    }

    // Else, sample ready to be computed
    float t = 1.0f - (phase - ratio); // Time offset?

    phase -= ratio;

    float t2 = t*t; // t^2
    float t3 = t2*t; // t^3
    float p0 = (float)buf[0];
    float p1 = (float)buf[1];
    float p2 = (float)buf[2];
    float p3 = (float)buf[3];
    float result = 0.5*((2.0*p1) + (-p0+p2)*t + (2*p0-5*p1+4*p2-p3)*t2
                    + (-p0+3*p1-3*p2+p3)*t3);

    ml_sample = (int32_t)result;
    return true;



}

void ECG::detectRPeak() {
// Robust peak detection state machine
    switch(peak_state){
        // Precondition that buffers and filters are intialized
        case INIT:
            // This state is to allow initial filter fill not to skew thresholds in learning phase
            if(nsamp_pt < 750){
                // LET EVERYTHING STABILIZE
                if(nsamp_pt == 0){
                    Serial.printf("Initializing system...\n");
                }
            } else {
                peak_state = LEARNING_P1;
                nsamp = 0;
            }
        break;
        case LEARNING_P1:
            // LEARNING PHASE 1 measure max values over 2s
            
            if(curr_integrated > max_int){
                max_int = curr_integrated;
            }
            if(ecg_bpf_buf[0] > max_bpf){
                max_bpf = ecg_bpf_buf[0];
            }
            if(nsamp >= INIT_SAMPLES){
                // LEARNING PHASE 2 Initialize thresholds on first few samples
                spki = 0.15f * max_int; // These are unsure values for 
                npki = 0.5f * spki;
                threshold_i1 = npki + 0.25f*(spki-npki);
                threshold_i2 = threshold_i1*0.5; // Set noise threshold as half
                spkf = 0.125f * max_bpf;
                npkf = 0.5f * spkf;
                threshold_f1 = npkf + 0.25f*(spkf-npkf);
                threshold_f2 = threshold_f1*0.5;

                Serial.printf("Using thresholds:\n");
                Serial.printf("i1 = %.2f\n", threshold_i1);
                Serial.printf("i2 = %.2f\n", threshold_i2);
                Serial.printf("f1 = %.2f\n", threshold_f1);
                Serial.printf("f2 = %.2f\n", threshold_f2);
                 Serial.printf("Learning phase complete, beginning search...\n");
        
                peak_state = SEARCH_PEAK;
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

void ECG::extractFeatures(uint32_t bpf_peak_index, int rr_int){
    // Extract features
    // Using BPF index
    // Go into filtered 400Hz buffer
    static bool oneshot = true;
    uint32_t bpf_filt_latency = (BPF_SIZE-1)/2;
    int32_t est_raw_peak_idx = bpf_peak_index + bpf_filt_latency;

    // Probably not exact, so search around 5 or so samples
    int32_t search_center_idx = (PTIndex - est_raw_peak_idx - 1 + WINDOW_SIZE) % WINDOW_SIZE;
    int32_t max_val = windowPT[search_center_idx];
    int32_t final_peak_idx = search_center_idx;
    for(int i=-5; i<=5; i++){
        int s_idx = (search_center_idx + i + WINDOW_SIZE) % WINDOW_SIZE;
        if(windowPT[s_idx] > max_val){
            max_val = windowPT[s_idx];
            final_peak_idx = s_idx;
        }
    }
    // final_peak_idx now has final index in "RAW" (400Hz LPF buffer)
    int time_diff = (bpf_peak_index - final_peak_idx)*2; // Time difference between peaks due to filt latency (convert to ms)
    // ^ timestamp is relative to 400Hz signal and is incremented

    // Baseline calculation - back up 70 ms to be in center of baseline area
    int32_t backup_n = 12;
    int32_t backup_idx = (final_peak_idx - backup_n + WINDOW_SIZE) % WINDOW_SIZE;
    int tempsum = 0;
    for(int i=-6; i<6; i++){ // In center of Baseline window
        int avg_idx = (backup_idx + i + WINDOW_SIZE) % WINDOW_SIZE;
        tempsum += windowPT[avg_idx];
        // Serial.printf("Adding baseline value to tempsum: %d\n", windowPT[avg_idx]);
    }
    // J-point calculation - start from peak
    int32_t prev_val = windowPT[final_peak_idx];
    int j_idx;
    int swave_idx;
    for(int i=1; i<20; i++){
        swave_idx = (final_peak_idx + i + WINDOW_SIZE) % WINDOW_SIZE;
        if(windowPT[swave_idx] > prev_val){
            // No longer decreasing! found S wave
            // Correct exact peak was 1 sample ago
            swave_idx = (swave_idx - 1 + WINDOW_SIZE) % WINDOW_SIZE;
            j_idx = swave_idx;
            break;
        }
        prev_val = windowPT[swave_idx];
    }
    // Jpoint should be ~10ms after S wave (j_idx stores current swave_idx now)
    j_idx = (j_idx + 5 + WINDOW_SIZE) % WINDOW_SIZE; // 5 samples @ 400Hz
    // j_idx now contains final jpoint idx

    // Populate features
    ECG_Features.bl_amplitude = (int32_t)(tempsum / backup_n);
    ECG_Features.r_peak_amplitude = max_val - ECG_Features.bl_amplitude;
    ECG_Features.r_peak_time = timestamp - time_diff;
    ECG_Features.rr_interval = rr_int*5; // In ms
    ECG_Features.heart_rate = 60000.0f/ECG_Features.rr_interval;
    ECG_Features.j_point_amplitude = windowPT[j_idx] - ECG_Features.bl_amplitude;
    updateHRV(ECG_Features.rr_interval);

    Serial.printf("ECG Feature Dump\n");
    Serial.printf("Heart Rate (BPM): %.2f\n", 60000.0f/ECG_Features.rr_interval);
    digitalWrite(LED_BUILTIN, !led_state_ecg);
    led_state_ecg = !led_state_ecg;
    Serial.printf("Baseline Amplitude: %d\n", ECG_Features.bl_amplitude);
    Serial.printf("R Peak Amplitude: %d\n", ECG_Features.r_peak_amplitude);
    Serial.printf("R Peak Time (Epoch ms): %llu\n", ECG_Features.r_peak_time);
    Serial.printf("J Point Amplitude: %d\n", ECG_Features.j_point_amplitude); // Will add R peak time whenever backend ppl tell me what time format to use...
    Serial.printf("Heart Rate Variability: %.2f\n", ECG_Features.hrv);
    Serial.printf("\n\n");
    // Form feature packet (would be normal feature struct, but features only needs subset)
    ECG_feature_packet.heart_rate = (60000.0f/ECG_Features.rr_interval);
    ECG_feature_packet.hrv = ECG_Features.hrv;
    ECG_feature_packet.rp_time = ECG_Features.r_peak_time;
    
    feature_ready = true;
     // Capture the 250Hz interpolated signal
    if(num_rr % 5 == 0){ // Get like 5th rr interval once it's settled and got going
        oneshot = false;
       // printDebugFeatures(bpf_peak_index, j_idx, backup_idx, ECG_Features.bl_amplitude); // Marks final peak, jpoint, and baseline middle idx
    }
}

void ECG::updateHRV(int32_t rr_int_ms){
    // Add incoming RR interval to HRV buffer (larger than PT one)
    hrv_buf[hrv_idx] = rr_int_ms;
    hrv_idx = (hrv_idx + 1) % HRV_WIN;

    if(hrv_count < HRV_WIN){
        hrv_count++; // in case less than (for final formula)
    } // else, will stop when it hits 30

    if(hrv_count < 2){
        return; // Dont have enough beats to even calculate 1!
    }

    // RMSSD formula is sqrt((sum of diffs^2)/(hrv_count-1))
    int64_t sum_diffs = 0;
    uint8_t calc_count = 0;
    for(int i=0; i<hrv_count-1; i++){
        int curr_idx = (hrv_idx - 1 - i + HRV_WIN) % HRV_WIN; 
        int prev_idx = (hrv_idx - 2 - i + HRV_WIN) % HRV_WIN;
        int32_t diff = hrv_buf[curr_idx] - hrv_buf[prev_idx];

        if(abs(diff) < 300){
            // Cut out values greater than 300ms variation (prob dead...)
            sum_diffs += (int64_t)diff*diff;
            calc_count++; // Maintain separate count of ones that were actually legit
        }
    }
    if(calc_count > 0){ // divide by 0 protection
        ECG_Features.hrv = sqrt((float)sum_diffs/((float)calc_count));
    } else {
        ECG_Features.hrv = 0.0f; // Set 0 for now?
    }
    
}

void ECG::printDebugFeatures(int32_t r_idx, int32_t j_idx, int32_t bl_idx, int32_t bl_val) {
    // We want to print the buffer chronologically (Oldest -> Newest)
    // The "Head" of the circular buffer is PTIndex.
    // So Oldest = PTIndex. Newest = PTIndex - 1.

    #if SENDML
    // Make sure that r_idx parameter is bpf_peak_index
    uint32_t bpf_filt_latency = (BPF_SIZE-1)/2;
    int32_t est_ml_peak_idx = r_idx + bpf_filt_latency;
    Serial.printf("est ml peak idx: %d\n", est_ml_peak_idx);
    int search_window = 10; // search 5 samples each side
    int max_ml_index = (ml_index - (int32_t)(est_ml_peak_idx*1.25) - 1 + ML_WINDOW_SIZE) % ML_WINDOW_SIZE;
    int curr_ml_peak = mlWindow[max_ml_index]; // Guess this first
    //curr_peak should be max, but let's search around just to make sure
    for(uint32_t i=-search_window; i<=search_window; i++){
        int curr = (max_ml_index + i + ML_WINDOW_SIZE) % ML_WINDOW_SIZE;
        if(fabsf(mlWindow[curr]) > curr_ml_peak) {
            curr_ml_peak = mlWindow[curr];
            max_ml_index = curr;
        }
    }

    // Serial.printf("Max ML peak index: %d\n", max_ml_index);
    // Serial.printf("Max BPF peak index: %d\n", r_idx);

    for(int i=-125; i<=125; i++){
        int idx = (max_ml_index + i + ML_WINDOW_SIZE) % ML_WINDOW_SIZE;
        int32_t signal = mlWindow[idx];
        int32_t marker = 0;
        if(idx == max_ml_index){
            marker = 5000;
        }
        //sendSerialECG(0, signal, marker, 0, 0);
        //delay(4);
    }


    #else
    int samples_before = 125;
    int samples_after = 125;

    int total_print_len = samples_before + samples_after;
    int start_print_idx = (r_idx - samples_before + WINDOW_SIZE) % WINDOW_SIZE;
    
    for (int i = 0; i < total_print_len; i++) {
        // Calculate the actual index in the circular buffer
        int actual_idx = (start_print_idx + i) % WINDOW_SIZE;
        //Serial.printf("Current idx: %d\n", actual_idx);
        
        int32_t signal = windowPT[actual_idx];
        
        // Create a "Marker" signal that is 0 unless it hits a feature index
        int32_t marker = 0; // Default to 0 for visualization

        if (actual_idx == r_idx) {
            marker = 5000; // Huge spike for R-Peak
        } else if(actual_idx == bl_idx){
            marker = 4000; // mid range spike for BL idx
        } else if (actual_idx == j_idx) {
            marker = 2000; // Medium spike for J-point
        }
        //sendSerialECG(0, signal, marker, 0, 0);
    }
    #endif
    
}


bool ECG::getPeakWindow(float* buffer) {
    if(!windowSend) return false;
    for(uint16_t i=0; i<WINDOW_SIZE; i++){
        buffer[i] = peakWindow[i];
    }
    windowSend = false; // clear after reading
    return true;
}



void ECG::sendSerialECG(uint32_t timestamp, int32_t bpf_filt, int32_t raw, int32_t integrated, int32_t marked){
  msg[0] = 0x55; // Header

  msg[1] = (uint8_t)(timestamp & 0xFF);
  msg[2] = (uint8_t)((timestamp >> 8) & 0xFF);
  msg[3] = (uint8_t)((timestamp >> 16) & 0xFF);
  msg[4] = (uint8_t)((timestamp >> 24) & 0xFF);

  msg[5] = (uint8_t)(bpf_filt & 0xFF);
  msg[6] = (uint8_t)((bpf_filt >> 8) & 0xFF);
  msg[7] = (uint8_t)((bpf_filt >> 16) & 0xFF);
  msg[8] = (uint8_t)((bpf_filt >> 24) & 0xFF);

  msg[9] = (uint8_t)(raw & 0xFF);
  msg[10] = (uint8_t)((raw >> 8) & 0xFF);
  msg[11] = (uint8_t)((raw >> 16) & 0xFF);
  msg[12] = (uint8_t)((raw >> 24) & 0xFF);

  msg[13] = (uint8_t)(integrated & 0xFF);
  msg[14] = (uint8_t)((integrated >> 8) & 0xFF);
  msg[15] = (uint8_t)((integrated >> 16) & 0xFF);
  msg[16] = (uint8_t)((integrated >> 24) & 0xFF);

  msg[17] = (uint8_t)(marked & 0xFF);
  msg[18] = (uint8_t)((marked >> 8) & 0xFF);
  msg[19] = (uint8_t)((marked >> 16) & 0xFF);
  msg[20] = (uint8_t)((marked >> 24) & 0xFF);


  msg[SERIAL_LENGTH-1] = msg[1];
  for(int i=2; i<SERIAL_LENGTH-1; i++){
    msg[SERIAL_LENGTH-1] = (byte) (msg[SERIAL_LENGTH-1] + msg[i]);
  }

  Serial.write(msg, SERIAL_LENGTH);

  Serial.flush();

}
