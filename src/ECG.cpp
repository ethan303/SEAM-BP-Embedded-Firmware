#include "../lib/ECG.h"
#include <Arduino.h>
#include <math.h>

extern NimBLECharacteristic* HrChar;
extern NimBLECharacteristic* HrvChar;
extern bool ble_connected;
extern QueueHandle_t bleQueue_h;


ECG::ECG() {}

void ECG::begin() {
    // Initialize ADS1219 module
    bool status;
    status = ads1219.begin(); // Uses default, so maps it to Wire(0), which is same bus that MAX86174A is on, as well as default i2c address 0x40
    status &= ads1219.setInputMultiplexer(ADS1219_CONFIG_MUX_SINGLE_0);
    status &= ads1219.setConversionMode(ADS1219_CONVERSION_CONTINUOUS);
    status &= ads1219.setDataRate(ADS1219_DATA_RATE_1000SPS); // HIGH sample freq
    #if DEBUG
        status &= ads1219.startSync(); // Starts conversions if in debug mode (always running)
    #endif
    
    if(!status){
        Serial.printf("SETUP: Failed to start ADS1219\n");
    } else {
        Serial.printf("SETUP: Successfully started ADS1219\n");
    }
}

void ECG::update(int32_t incoming_sample) {
    static bool toggle = true;
    raw_sample = incoming_sample;
    nsamp++;
    firFilter(raw_sample); // LPF for 1kHz oversampled data
    ds_count++;
    if(ds_count >= 4){ // Decimation to 250Hz after LPF
        ds_samp_ready = true; // -> for debugging purposes, for synchronizing sending PT samples over MQTT
        ds_count = 0; // Reset count
        ds_sample = (int32_t)ecg_hf_lpf_buf[0];
        nsamp_ds++;
        if(nsamp_ds % 250 == 0){
            // 1s passed, set wf_ready
            wf_ready = true;
        }
        rpeak_filter(ds_sample);
        if(nsamp_ds >= FS_L){ // Only run peak detector after 1s to let filters settle
            detect_rpeak();
            update_baseline();
            if(window_wait && nsamp_ds == nsamp_target){
                window_wait = false;
                get_transmission_window(); // Populate transmission buffer with data!
                ecg_features_ready = true;
            }
            switch(rpeak_state){
                case INIT:          if(nsamp_ds % 50 == 0) { digitalWrite(LED_BUILTIN, toggle); toggle = !toggle; } break;
                case LEARNING:      if(nsamp_ds % 100 == 0) { digitalWrite(LED_BUILTIN, toggle); toggle = !toggle; } break;
                case SEARCH_PEAK:   if(nsamp_ds % 250 == 0) { digitalWrite(LED_BUILTIN, toggle); toggle = !toggle; } break;
                case UNSTABLE:      if(nsamp_ds % 25 == 0) { digitalWrite(LED_BUILTIN, toggle); toggle = !toggle; } break;
            }
        }

    }
}

void ECG::firFilter(int32_t samp) {
    // shift raw history buffer
    // numCoefficients_BPF == numCoefficients_LPF
    for (int i = HF_LPF_L - 1; i > 0; i--) {
        raw_buf[i] = raw_buf[i - 1];
        ecg_hf_lpf_buf[i] = ecg_hf_lpf_buf[i - 1];
    }
    raw_buf[0] = samp;

    // Convolution
    float tempsum = 0;
    for(int i = 0; i < HF_LPF_L; i++){
        tempsum += raw_buf[i] * HF_ECG_LPF[i];
    }
    ecg_hf_lpf_buf[0] = tempsum;

}

void ECG::rpeak_filter(int32_t raw_sample){
    // 1.) Shift all buffers first
	double temp; 
    for(int i = RP_XFILT_LEN - 1; i > 0; i--) 
        rp_x[i] = rp_x[i-1];
    for(int i = RP_YFILT_LEN - 1; i > 0; i--) 
        rp_y[i] = rp_y[i-1];
    for(int i = RP_ZFILT_LEN - 1; i > 0; i--)
        rp_z[i] = rp_z[i-1];
    

    rp_x[0] = raw_sample;
    temp = 1.3073*rp_y[1]-.49184*rp_y[2]+.046133*rp_x[0]+.092265*rp_x[1]+.046133*rp_x[2];
	if (temp > 0)
		temp+=0.5;
	else
		temp-=0.5;

    rp_y[0] = (int) temp; 

	rp_z[0]=rp_z[1]-(rp_y[0]>>5)+rp_y[16]-rp_y[17]+(rp_y[32]>>5);
}


void ECG::update_baseline() {
    // Windowed baseline: non-overlapping 50-sample blocks. One mean per block -> step plot.
    // A step/jump between blocks = baseline shift -> hint that data may be bad (hands shifting, touch on/off).
    // Use LPF output y[0] (not BPF z[0]) so baseline tracks DC/low-frequency level.
    static int32_t bl_prev = 0; // For derivative calculation
    int32_t cur = rp_y[0];
    if (n_baseline < BASELINE_WINDOW_ECG) {
        sum_baseline += cur;
        n_baseline++;
        if (n_baseline == BASELINE_WINDOW_ECG) {
            // Block complete: one baseline value for this whole block (step; jumps = baseline shift)
            int32_t bl = (int32_t)(sum_baseline / BASELINE_WINDOW_ECG);
            int32_t bl_diff = bl - bl_prev;
            for(int i = 4; i > 0; i--){
                bl_diff_history[i] = bl_diff_history[i-1];
            }
            bl_diff_history[0] = abs(bl_diff);
            //Serial.printf("Current bl_diff_history: %d\n", abs(bl_diff));
            if(abs(bl_diff) > BASELINE_UNSTABLE_THRESH_ECG && rpeak_state != UNSTABLE && rpeak_state != WAKE){
                prev_rpeak_state = rpeak_state;
                rpeak_state = UNSTABLE;
                Serial.printf("PROCESSING: [ECG] - Baseline unstable! Putting peak state in UNSTABLE\n");
            }
            n_baseline = 0;
            sum_baseline = 0;
            bl_prev = bl;
        }
    }
}


int32_t ECG::detect_rpeak() {
    // Robust peak detection state machine
    int RR_int = 0; // Set default to 0
    uint8_t good_diff_count;
    uint8_t wake_good_count;

    // Periodic state report every 200 samples (~1 second at 200 Hz)
    if (nsamp_ds % 200 == 0) {
        const char* stateStr = (rpeak_state == INIT) ? "INIT" :
                               (rpeak_state == LEARNING) ? "LEARNING" :
                               (rpeak_state == SEARCH_PEAK) ? "SEARCH_PEAK" :
                               (rpeak_state == WAKE) ? "WAKE" : "UNSTABLE";
        // Serial.printf("[ECG DEBUG] State: %s | nsamp_ds=%lu | z[0]=%d | spkf=%d | npkf=%d | peakf=%d\n",
        //               stateStr, nsamp_ds, rp_z[0], spkf, npkf, peakf);
    }


    switch(rpeak_state){
        // Precondition that buffers and filters are intialized
        case INIT:
            /*  INIT STATE
                Takes 3s to calculate initial threshold for learning phase
            */
            init_counter++;
            if(rp_z[0] > rp_max_sample){ // Just finding max val here
                rp_max_sample = rp_z[0];
            }
            rp_avg_sample += rp_z[0]; // Accumulate sum for avg calculation
            if(init_counter >= 4*FS_L){ // Finished running initial threshold phase (3s)
                rp_avg_sample /= 3*FS_L; // Average
                rp_initial_threshold = (rp_max_sample - rp_avg_sample)/2 + rp_avg_sample;
                rr_int_count = 0; // RR history for SEARCH_PEAK; filled again at end of LEARNING
                rpeak_state = LEARNING;
                #if DEBUG == 1
                // Serial.printf("[ECG DEBUG] INIT -> LEARNING | maxSamp=%d | avgSamp=%lld | initThreshold=%d\n",
                //               rp_max_sample, rp_avg_sample, rp_initial_threshold);
                #endif
                Serial.printf("PROCESSING: [ECG] - Learning...\n");
            }
        break;

        case LEARNING:
             /*  LEARNING STATE
                Takes 2 more seconds to calculate other thresholds for learning phase
            */
            init_counter++;
            if(rp_z[0] > rp_z[1]){
                // Have slope rise currently
                NewSlopeRise = true;
            } else {
                NewSlopeRise = false;
            }

            if(OldSlopeRise && !NewSlopeRise){  // Detected falling now from last slope detected
                if(rp_z[1] > rp_initial_threshold){ // Possible R-Peak detected? (1 samp in the past is peak in this case)
                    for(int i = RP_LENGTH-1; i > 0; i--){
                        rp_buf[i].peak_val = rp_buf[i-1].peak_val;
                        rp_buf[i].peak_time = rp_buf[i-1].peak_time;
                    }
                    rp_buf[0].peak_val = rp_z[1];
                    rp_buf[0].peak_time = nsamp_ds-1;
                    rp_num_init_peaks++;
                } else { // Didn't meet initial threshold, keep # of false peaks & running sum for noise calculation
                    rp_noise_estimate += rp_z[1];
                    rp_num_false_peaks++;
                }
            }
            OldSlopeRise = NewSlopeRise;
            if(init_counter >= 5*FS_L + 4*FS_L){ // End of 2s period (we might shorten this for the bottle)
                if(rp_num_init_peaks >= 2){ // Need div by 0 protection
                    // Now calculate noise, signal and peak thresholds as well as rr thresholds
                    // IMPORTANT: WE WILL HAVE N-1 RR INTERVALS, NOT N
                    int temp = 0;
                    int avg_rr = 0;
                    uint32_t n_peaks = (rp_num_init_peaks > RP_LENGTH) ? RP_LENGTH : rp_num_init_peaks; // Cap peaks to RP_LENGTH if needed here
                    uint32_t n_intervals = n_peaks - 1; // Number of RR intervals = peaks - 1
                    for(int i = 0; i < (int)n_intervals; i++){
                        rr_ints[i] = rp_buf[i].peak_time - rp_buf[i+1].peak_time;
                        temp += rp_buf[i].peak_val;
                        avg_rr += rr_ints[i];
                    }
                    temp += rp_buf[n_peaks-1].peak_val; // Add last peak val (edge case)
                    avg_rr /= (int)n_intervals; // Average only over intervals we actually have
                    rr_int_count = n_intervals; // So SEARCH_PEAK averages over a full window, not RP_LENGTH garbage

                    npkf = (rp_num_false_peaks >= 1) ? rp_noise_estimate/rp_num_false_peaks : 0;  // Use actual count (no cap here since not indexed)
                    spkf = temp/n_peaks;                    // Use capped count (only that many in rp_buf)
                    peakf = npkf + (spkf-npkf) * 0.5f;
                    if (avg_rr <= 0) avg_rr = (int)FS_L;
                    rr_low = rp_buf[0].peak_time + (uint32_t)(0.7f * avg_rr);
                    rr_high = rp_buf[0].peak_time + (uint32_t)(1.3f * avg_rr);
                    rr_missed = rp_buf[0].peak_time + (uint32_t)(1.6f * avg_rr);
                    if (rr_high < nsamp_ds) {
                        rr_low = nsamp_ds + (uint32_t)(0.7f * avg_rr);
                        rr_high = nsamp_ds + (uint32_t)(1.3f * avg_rr);
                        rr_missed = nsamp_ds + (uint32_t)(1.6f * avg_rr);
                    }
                } else {
                    // No peaks for threshold learning, use safe defaults here
                    rr_int_count = 0; // No valid rr_ints[] from this session
                    Serial.printf("PROCESSING: [ECG] - No peaks or false peaks, using safe defaults\n");
                    npkf = (rp_noise_estimate > 0 && rp_num_false_peaks > 0) ? (rp_noise_estimate/rp_num_false_peaks) : 0;
                    spkf = rp_initial_threshold;
                    peakf = npkf + (spkf-npkf) * 0.5f;
                    rr_low = nsamp_ds + (uint64_t)(0.7*FS_L);
                    rr_high = nsamp_ds + (uint64_t)(1.3*FS_L);
                    rr_missed = nsamp_ds + (uint64_t)(1.6*FS_L);
                }
                rpeak_state = SEARCH_PEAK;
                skip_first_peak = true;
                #if DEBUG == 1
                // Serial.printf("[ECG DEBUG] LEARNING -> SEARCH_PEAK | initPeaks=%lu | falsePeaks=%lu | spkf=%d | npkf=%d | peakf=%d\n",
                //               rp_num_init_peaks, rp_num_false_peaks, spkf, npkf, peakf);
                // Serial.printf("[ECG DEBUG]   rr_low=%lu | rr_high=%lu | rr_missed=%lu\n", rr_low, rr_high, rr_missed);
                #endif
                Serial.printf("PROCESSING: [ECG] - Learning complete. Searching for peaks...\n");
            }
        break;
        
        case SEARCH_PEAK:
            /*
                SEARCH_PEAK state
            */
            if(rp_z[0] > rp_z[1]){
                NewSlopeRise = true;
            } else {
                NewSlopeRise = false;
            }

            // Check if we missed the beat yet (past expected window without confirmed peak)
            if(nsamp_ds >= rr_missed){
                #if DEBUG == 1
                // Serial.printf("[ECG DEBUG] MISSED PEAK at nsamp_ds=%lu | rr_missed=%lu | using candidate val=%d time=%lu\n",
                //               nsamp_ds, rr_missed, rp_max_candidate, rp_max_candidate_time);
                #endif
                // Check if we have a valid candidate
                const bool no_valid_candidate = (rp_max_candidate == -99999 || rp_max_candidate_time == 0);
                if (no_valid_candidate) {
                    // This is extra protection here, we ideally shouldn't ever be in this state...
                    int avg_rr = 0;
                    int divisor = (rr_int_count == 0) ? 1 : rr_int_count;
                    for (int i = 0; i < divisor; i++) avg_rr += rr_ints[i];
                    avg_rr /= divisor;
                    if (avg_rr <= 0) avg_rr = (int)FS_L;
                    if (avg_rr > (int)(1.5f * FS_L)) avg_rr = (int)(1.5f * FS_L);  // cap ~45 BPM
                    rr_low = nsamp_ds + (uint32_t)(0.7f * avg_rr);
                    rr_high = nsamp_ds + (uint32_t)(1.3f * avg_rr);
                    rr_missed = nsamp_ds + (uint32_t)(1.6f * avg_rr);
                    rp_max_candidate = -99999;
                    rp_max_candidate_time = 0;
                    Serial.printf("PROCESSING: [ECG] - No candidate\n");
                    #if DEBUG == 1
                    // Serial.printf("[ECG DEBUG] No candidate: advance window only. rr_low=%lu rr_high=%lu rr_missed=%lu\n", rr_low, rr_high, rr_missed);
                    #endif
                } else {
                    // We have a valid candidate, so update the buffer and calculate the RR interval
                    for(int i = RP_LENGTH-1; i > 0; i--){
                        rp_buf[i].peak_val = rp_buf[i-1].peak_val;
                        rp_buf[i].peak_time = rp_buf[i-1].peak_time;
                        rr_ints[i] = rr_ints[i-1];
                    }
                    rp_buf[0].peak_val = rp_max_candidate;
                    rp_buf[0].peak_time = rp_max_candidate_time;
                    rr_ints[0] = (int32_t)(rp_buf[0].peak_time - rp_buf[1].peak_time);
                    RR_int = (uint16_t)rr_ints[0];
                    if (rr_int_count < RP_LENGTH) {
                        rr_int_count++;
                    }
                    uint32_t missed_offset = nsamp_ds - rp_max_candidate_time;

                    int avg_rr = 0;
                    int avg_rr_val = 0;
                    int n_prev = (int)rr_int_count - 1; // intervals rr_ints[1..rr_int_count-1]
                    if (n_prev < 1) n_prev = 1;
                    for(int i = 1; i < (int)rr_int_count; i++){
                        avg_rr += rr_ints[i];
                        avg_rr_val += rp_buf[i].peak_val;
                    }
                    avg_rr /= n_prev;
                    avg_rr_val /= n_prev;
                    if (avg_rr <= 0) avg_rr = (int)FS_L;
                    if (avg_rr > (int)(1.5f * FS_L)) avg_rr = (int)(1.5f * FS_L);

                    rr_low   = rp_buf[0].peak_time + (uint32_t)(0.7f * avg_rr);
                    rr_high  = rp_buf[0].peak_time + (uint32_t)(1.3f * avg_rr);
                    rr_missed = rp_buf[0].peak_time + (uint32_t)(1.6f * avg_rr);
                    if (rr_high < nsamp_ds || rr_low >= rr_high || rr_high >= rr_missed) {
                        rr_low   = nsamp_ds + (uint32_t)(0.7f * avg_rr);
                        rr_high  = nsamp_ds + (uint32_t)(1.3f * avg_rr);
                        rr_missed = nsamp_ds + (uint32_t)(1.6f * avg_rr);
                    }
                    if (rr_low >= rr_high) { rr_high = rr_low + (uint32_t)(0.6f * avg_rr); rr_missed = rr_high + (uint32_t)(0.3f * avg_rr); }
                    if (rr_high >= rr_missed) rr_missed = rr_high + (uint32_t)(0.3f * avg_rr);

                    spkf = 0.125*avg_rr_val + 0.875*spkf;
                    peakf = npkf + (spkf-npkf)*0.5f;
                    #if DEBUG == 1
                    // Serial.printf("New RR Thresholds: \n");
                    // Serial.print("rr_low: "); Serial.println(rr_low);
                    // Serial.print("rr_high: "); Serial.println(rr_high);
                    // Serial.print("rr_missed: "); Serial.println(rr_missed);
                    #endif
                    extract_features(RR_int, RP_RAW_PEAK_INDEX + missed_offset);
                    rp_max_candidate = -99999;
                    rp_max_candidate_time = 0;
                }
            } else {
                // Not missed, so check for peak candidate
                if(OldSlopeRise && !NewSlopeRise){ // Detected falling edge, check if it's a peak candidate
                    if(rp_z[1] < peakf){ // Below threshold, so noise, update values and max candidates/times
                        npkf = 0.125*rp_z[1] + 0.875*npkf; // Update noise threshold
                        peakf = npkf + (spkf-npkf)*0.5f;
                        #if DEBUG == 1
                        //Serial.printf("[ECG DEBUG] NOISE rejected | z[1]=%d < peakf=%d | updated npkf=%d peakf=%d\n",
                        //              rp_z[1], peakf, npkf, peakf);
                        #endif
                        if(rp_z[0] > rp_max_candidate && (nsamp_ds >= rr_low) && (nsamp_ds <= rr_high)){ // Only update max candidate if it's within the expected RR interval, otherwise it could be a large noise spike
                            rp_max_candidate = rp_z[0];
                            rp_max_candidate_time = nsamp_ds;
                        }
                    } else { // Else, this could be a peak, check the window/timing based on previous rpeaks
                        if(nsamp_ds >= rr_low){ // Within expected RR interval, so good candidate
                            // Raw sample aligned with current z (legacy: x[Y_TO_X_DELAY+Z_TO_Y_DELAY+1], must be < XFILT_LEN)
                            rp_det = (RP_RAW_PEAK_INDEX < RP_XFILT_LEN) ? rp_x[RP_RAW_PEAK_INDEX] : rp_x[0];
                            rp_value = rp_z[1];
                            RR_int = nsamp_ds - rp_buf[0].peak_time;
                            // Serial.printf("Raw RR INT: %d\n", RR_int);
                            // Reject if RR outside 45–200 BPM (samples: 60 = 200 BPM, 267 = 45 BPM); store as candidate for missed-peak path
                            // Though, don't skip this if this is a first peak, we want to sync back up with the heartbeats
                            if ((RR_int <= (uint32_t)((60000/130) * FS_L / 1000)) || (RR_int >= (uint32_t)((60000/45) * FS_L / 1000)) && !skip_first_peak) {
                                if (rp_z[1] > rp_max_candidate) { rp_max_candidate = rp_z[1]; rp_max_candidate_time = nsamp_ds; }
                                Serial.printf("PROCESSING: [ECG] - Rejecting out of range peak\n");
                                prev_rpeak_state = rpeak_state; // Store current into previous
                                rpeak_state = UNSTABLE; // Also unstable when we see a bad BPM or RR interval
                                bad_rr = true;
                                return 0;
                            }
                            if(skip_first_peak){
                                // First peak after LEARNING/UNSTABLE/WAKE exit, don't use it as an RR_int
                                skip_first_peak = false;
                                rp_buf[0].peak_val = rp_value;
                                rp_buf[0].peak_time = nsamp_ds;

                                int avg_rr = 0;
                                uint32_t n_rr = rr_int_count; // We shouldn't have any rr_ints right now
                                if (n_rr == 0) {
                                    avg_rr = (int)FS_L;
                                } else {
                                    for(uint32_t i = 0; i < n_rr; i++) avg_rr += rr_ints[i];
                                    avg_rr /= (int)n_rr;
                                }
                                if(avg_rr <= 0) avg_rr = (int)FS_L;

                                rr_low = nsamp_ds + (uint32_t)(0.7f * avg_rr);
                                rr_high = nsamp_ds + (uint32_t)(1.3f * avg_rr);
                                rr_missed = nsamp_ds + (uint32_t)(1.6f * avg_rr);
                                spkf = 0.125*rp_value + 0.875*spkf;
                                peakf = npkf + (spkf-npkf)*0.5f;
                                rp_max_candidate = -99999;
                                rp_max_candidate_time = 0;
                                RR_int = 0;

                                #if DEBUG == 1
                                // Serial.printf("[ECG DEBUG] RE-LOCK PEAK at nsamp_ds=%lu | anchoring only (skipped RR=%d)\n",
                                //               nsamp_ds, (int)(nsamp_ds - rp_buf[0].peak_time));
                                // Serial.printf("[ECG DEBUG]   re-lock window: rr_low=%lu | rr_high=%lu | rr_missed=%lu\n", rr_low, rr_high, rr_missed);
                                #endif
                            } else {
                                // Normal peak detection
                                int avg_rr = 0;
                                for(int i=RP_LENGTH-1; i > 0; i--){
                                    rr_ints[i] = rr_ints[i-1];
                                }
                                rr_ints[0] = RR_int;
                                if(rr_int_count < RP_LENGTH) { rr_int_count++; }
                                for(int i = 0; i < rr_int_count; i++){
                                    avg_rr += rr_ints[i];
                                }
                                avg_rr /= rr_int_count;

                                // Now update window variables (next expected peak window)
                                rr_low = nsamp_ds + (uint64_t)(0.7 * avg_rr);
                                rr_high = nsamp_ds + (uint64_t)(1.3 * avg_rr);
                                rr_missed = nsamp_ds + (uint64_t)(1.6 * avg_rr);
                                spkf = 0.125*rp_value + 0.875*spkf; // Update signal peak threshold
                                peakf = npkf + (spkf-npkf)*0.5f;

                                #if DEBUG == 1
                                    // Serial.printf("New RR Thresholds: \n");
                                    // Serial.print("rr_low: "); Serial.println(rr_low);
                                    // Serial.print("rr_high: "); Serial.println(rr_high);
                                    // Serial.print("rr_missed: "); Serial.println(rr_missed);
                                #endif
                                    for(int i = RP_LENGTH-1; i > 0; i--){ // Update detected peaks
                                    rp_buf[i].peak_val = rp_buf[i-1].peak_val;
                                    rp_buf[i].peak_time = rp_buf[i-1].peak_time;
                                }
                                rp_buf[0].peak_val = rp_value;
                                rp_buf[0].peak_time = nsamp_ds;
                                rp_max_candidate = -99999;
                                rp_max_candidate_time = 0;

                                #if DEBUG == 1
                                // Serial.printf("[ECG DEBUG] PEAK DETECTED at nsamp_ds=%lu | RR=%d samp (%d ms) | z_val=%d | spkf=%d | peakf=%d\n",
                                //             nsamp_ds, RR_int, (int)((RR_int*1000)/FS_L), rp_value, spkf, peakf);
                                // Serial.printf("[ECG DEBUG]   next window: rr_low=%lu | rr_high=%lu | rr_missed=%lu\n", rr_low, rr_high, rr_missed);
                                #endif

                                // Finally, extract features
                                extract_features(RR_int, RP_RAW_PEAK_INDEX);
                            } 
                        } else {
                            // Too early - reject for RR timing, but still track as candidate for missed-beat fallback
                            if(rp_z[0] > rp_max_candidate && nsamp_ds > rp_buf[0].peak_time){
                                rp_max_candidate = rp_z[0];
                                rp_max_candidate_time = nsamp_ds;
                            }
                            #if DEBUG == 1
                            // Serial.printf("[ECG DEBUG] PEAK TOO EARLY | nsamp_ds=%lu < rr_low=%lu | z[1]=%d (above peakf=%d but outside window)\n",
                            //               nsamp_ds, rr_low, rp_z[1], peakf);
                            #endif
                        }
                    }
                }
            }
            OldSlopeRise = NewSlopeRise;
            return RR_int;
        break;

        case UNSTABLE:
             /*  UNSTABLE STATE
                We were put in here because the baseline was unstable, meaning bad signal quality
                Observe baseline derivative until it stablizes and we can return to SEARCH_PEAK
            */
            // Will need to play around with threshold of windows until we're good to go again
            // Also will zero out raw buffer that will go to ML so model knows data is bad
            good_diff_count = 0;
            for(int i = 0; i < 5; i++){
                if(abs(bl_diff_history[i]) < BASELINE_UNSTABLE_THRESH_ECG){
                    good_diff_count++;
                }
            }
            if(good_diff_count == 5){
                rpeak_state = prev_rpeak_state;
                if(prev_rpeak_state == SEARCH_PEAK){
                    if(bad_rr){
                        bad_rr = false;
                        uint32_t avg_rr = (uint32_t)FS_L;
                        rr_low = nsamp_ds + (uint32_t)(0.3f * avg_rr);
                        rr_high = nsamp_ds + (uint32_t)(1.3f * avg_rr);
                        rr_missed = nsamp_ds + (uint32_t)(1.6f * avg_rr);
                        skip_first_peak = true;
                        Serial.printf("PROCESSING: [ECG] Baseline stable! Returning to SEARCH_PEAK (from bad_rr)\n");
                    } else {
                        // Baseline unstable (hands shifted or motion artifacts) return to SEARCH_PEAK with nominal 1s window
                        uint32_t avg_rr = (uint32_t)FS_L;
                        rr_low = nsamp_ds + (uint32_t)(0.7f * avg_rr);
                        rr_high = nsamp_ds + (uint32_t)(1.3f * avg_rr);
                        rr_missed = nsamp_ds + (uint32_t)(1.6f * avg_rr);
                        skip_first_peak = true;
                        Serial.printf("PROCESSING: [ECG] Baseline stable! Returning to SEARCH_PEAK\n");
                    }
                }
                // INIT and LEARNING: no extra logic, since init_counter preserves timing
                rp_max_candidate = -99999;
                rp_max_candidate_time = 0;
            }
        break;

        case WAKE:
            /* WAKE State:
                We were put here when the user touches the device in between sleeping. Need to reinitialize
                peak thresholds and windows
            */
            // Won't get interrupted by baseline instability, so we can just reset everything
            rpeak_state = INIT;
            init_counter = 0;
            rp_max_sample = 0;
            rp_avg_sample = 0;
            rp_initial_threshold = 0;
            rp_num_init_peaks = 0;
            rp_num_false_peaks = 0;
            rp_noise_estimate = 0;
            spkf = 0;
            npkf = 0;
            peakf = 0;
            rp_max_candidate = -99999;
            rp_max_candidate_time = 0;
            bad_rr = false;
            skip_first_peak = true;
            for(int i = 0; i < RP_LENGTH; i++){
                rp_buf[i].peak_val = 0;
                rp_buf[i].peak_time = 0;
                rr_ints[i] = 0;
            }
            rr_low = rr_high = rr_missed = 0;
            RR_int = 0;
            nsamp_target = 0;
            window_wait = false;
            n_baseline = 0;
            sum_baseline = 0;
            rr_int_count = 0;
            Serial.printf("PROCESSING: [ECG] Woke up from sleep, resetting state machine\n");
        break;
    }
    return 0;
}

void ECG::extract_features(uint16_t rr_int, uint32_t true_peak_index){
    // Extracts:
    /*
    - RR Interval (ms)
    - R-Peak Amplitude
    - Baseline Amplitude
    - Heart Rate (bpm) -> OVER BLE
    - Heart Rate Variability (ms) -> OVER BLE
    */
    // If we go back, the time of the peak (system time) is (millis() - true_peak_index*(1/200)*1000)
    curr_abs_peak_time = (millis() - true_peak_index*(1/200.0f)*1000);
    ECG_Features.rr_interval_ms = (uint32_t)((rr_int * 1000) / FS_L);           // ms
    if(ECG_Features.rr_interval_ms == 0){
        curr_heart_rate_bpm = 0; // Clamp to 0 to avoid potential div by 0
    } else {
        curr_heart_rate_bpm  = (60000.0f / ECG_Features.rr_interval_ms);        // BPM
    }
    int32_t backup_n = 20; // 100ms anchor, then average next 10 samples for baseline value
    int32_t start_idx = true_peak_index+backup_n;
    int64_t tempsum = 0;
    for(int i = start_idx; i < start_idx+10; i++){ // Average window of 50ms after backing up 100ms from rpeak
        tempsum += (int64_t)rp_x[i];
    }
    ECG_Features.baseline_amplitude = (int64_t)(tempsum/10.0f);
    ECG_Features.r_peak_amplitude = rp_x[true_peak_index] - ECG_Features.baseline_amplitude;
    update_hrv(ECG_Features.rr_interval_ms); // Input is rr_int in ms

    Serial.printf("PROCESSING: [ECG] - Peak found! BPM: %d\n", curr_heart_rate_bpm);
    //Serial.printf("PROCESSING: [ECG] true_peak_index: %d\n", true_peak_index);
    // Serial.printf("RR Interval (ms): %d\n", ECG_Features.rr_interval_ms);
    // Serial.printf("R Peak Amplitude: %d\n", ECG_Features.r_peak_amplitude);
    // Serial.printf("Baseline Amplitude: %d\n", ECG_Features.baseline_amplitude);
    // Serial.printf("Heart Rate (bpm): %d\n", ECG_Features.heart_rate);
    // Serial.printf("Heart Rate Variability (ms): %.1f\n", ECG_Features.hrv_ms);

    // ALL FEATURES EXTRACTED
    // Send over BLE beacon (given that BLE task awake)
    // Form BLE data packet
    ecg_features_ready = true;
    ecg_ble_packet.packet_type = BLE_ECG;
    ecg_ble_packet.hr = curr_heart_rate_bpm;
    ecg_ble_packet.hrv = curr_hrv_ms;
    xQueueSend(bleQueue_h, &ecg_ble_packet, 0); // Send to BLE task to transmit
}

void ECG::update_hrv(int32_t rr_int_ms){
    // Add incoming RR interval to HRV buffer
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
        curr_hrv_ms = sqrt((float)sum_diffs/((float)calc_count));
    } else {
        curr_hrv_ms = 0.0f; // Set 0 for now?
    }
    
}

void ECG::get_transmission_window(){
    // Precondition: We've waited long enough to get full window...
    for(int i = 0; i < 200; i++){
        transmit_buffer[i] = rp_x[199-i]; // iffy, check that this is right, I believe it's backwards
    }
}
