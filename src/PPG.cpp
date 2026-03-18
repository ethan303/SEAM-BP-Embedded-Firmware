#include "../lib/PPG.h"
#include <Arduino.h>
#include <stdlib.h>
#include <string.h>

int peakFlag = 0;
int dicroticNotchFlag = 0;
extern char ppg_config; // From main.cpp -> tells what PPG configuration we are using (for testing ideal config)
extern SemaphoreHandle_t i2c_lock;

void PPG::update(float input) {
    lpFilter(input);
    numSamp++;
    // Like ECG: use millis() for wall-clock time (same base as ECG abs_peak_time for PTT).
    timestamp = (uint64_t)millis();
    update_baseline();
    detectPeak();
}

PPG::PPG() : PPG("PPG") {}

PPG::PPG(const char* name) : label(name) {
    // Create MAX86174 object
    // ppg_sensor = new MAX86174(5,18);     moved initialization to main function

    for (int i = 0; i < NB; i++) {
        lp_history[i] = 0;
        filteredSample[i] = 0;
    }

    for(int i=0; i<3; i++){
        filtDerivative[i] = 0;
    }
    

    
    // Initialize zero crossing buffer
    for(int i=0; i<MAX_ZERO_CROSSINGS; i++){
        pulseStartIndices[i] = 0;
        pulseStartValues[i] = 0;
        pulseEndIndices[i] = 0;
        pulseEndValues[i] = 0;
    }

    numPulseStarts = 0;                  // Number of zero crossings in buffer
    numPulseEnds = 0;                    // Number of zero crossings in buffer

    // Initialize history buffers
    for(int i=0; i<HISTORY_BUFFER_SIZE; i++){
        filteredHistory[i] = 0;
        derivativeHistory[i] = 0;
        historyTimestamps[i] = 0;
    }
  
    for(int i=0; i<HISTORY_BUFFER_SIZE; i++){
        fiveSecWindow[i] = 0;
    }

    fiveSecIndex = 0;
    fullWindowReady = false;

    historyWriteIndex = 0;
    historyInitialized = false;

    currentMaxSlopeVal = 0.0;
    procState = INIT_PPG;
    if(strcmp(name, "670nm") == 0){
        // Need to adjust threshold for 670 (less)
        PPG_DER_THRESHOLD = -80;
        // Serial.printf("[670nm] - Changing PPG derivative threshold to 50");
    }
    
}

void PPG::lpFilter(float input){
    // Shift history buffer (raw input samples)
    for (int i = NB - 1; i > 0; i--) {
        lp_history[i] = lp_history[i - 1];
        filteredSample[i] = filteredSample[i - 1];
    }
    lp_history[0] = input;

    // Apply low-pass filter on raw samples
    float sum = 0;
    for (int i = 0; i < NB; i++) {
        sum += B[i] * lp_history[i];
    }
    filteredSample[0] = sum;
}

// void PPG::detectDicroticNotch(uint32_t startSampleIndex) {
//     // Walk backwards from the start flag (pulse peak) through derivative history.
//     // Index 0 = start (newest). Increasing index = older samples.
//     // Dicrotic notch: derivative[i-1] > 0 (newer) and derivative[i+1] < 0 (older).
//     // That zero crossing (neg->pos in forward time) is a local minimum = the notch.

//     uint32_t samplesAgo = numSamp - startSampleIndex;
//     uint32_t startBufIdx = (historyWriteIndex - 1 - samplesAgo + HISTORY_BUFFER_SIZE) % HISTORY_BUFFER_SIZE;

//     for (uint32_t i = 1; i <= 50; i++) {
//         uint32_t idx     = (startBufIdx - i     + HISTORY_BUFFER_SIZE) % HISTORY_BUFFER_SIZE;
//         uint32_t iNewer  = (startBufIdx - i + 1 + HISTORY_BUFFER_SIZE) % HISTORY_BUFFER_SIZE;
//         uint32_t iOlder  = (startBufIdx - i - 1 + HISTORY_BUFFER_SIZE) % HISTORY_BUFFER_SIZE;

//         if (derivativeHistory[iNewer] > 0 && derivativeHistory[iOlder] < 0) {
//             currentFeatures.dn_time = historyTimestamps[idx];
//             dicroticNotchFlag = 50000;

//             uint32_t notchSamp = startSampleIndex - i;
//             if (numSamp - notchSamp < CSV_BUF_SIZE)
//                 csvBuf[notchSamp % CSV_BUF_SIZE].dicroticNotchFlag = 50000;
//             return;
//         }
//     }
// }

void PPG::update_baseline(){
    // Calculates baselines in 25 sample windows (400ms)
    // If baseline derivative > threshold, unstable or bad signal quality
    static int32_t bl_prev = 0; // for deriv calculation
    int32_t cur = filteredSample[0];
    if(n_bl < BASELINE_WINDOW_PPG){
        sum_bl += (int64_t)cur;
        n_bl++;
        if(n_bl == BASELINE_WINDOW_PPG){
            int32_t bl = (int32_t)(sum_bl/BASELINE_WINDOW_PPG);
            int32_t bl_diff = bl - bl_prev;
            for(int i = 4; i > 0; i--){
                bl_diff_history[i] = bl_diff_history[i - 1];
            }
            bl_diff_history[0] = abs(bl_diff);
            if(abs(bl_diff) > BASELINE_UNSTABLE_THRESH_PPG && procState != UNSTABLE_PPG){
                prevProcState = procState;
                procState = UNSTABLE_PPG;
            }
            n_bl = 0; // Reset values for next window
            sum_bl = 0;
            bl_prev = bl;
        }
    }
}

void PPG::detectPeak() {
    if (numSamp < 2) {
        // Not enough samples to compute derivative
        return;
    }

    // compute derivative
    filtDerivative[1] = filtDerivative[0];
    filtDerivative[0] = filteredSample[0] - filteredSample[1];
    float rawDeriv = filtDerivative[0];  // Save unclamped derivative for CSV

    // Write current sample data into circular history buffers (before clamping derivative)
    filteredHistory[historyWriteIndex] = filteredSample[0];
    derivativeHistory[historyWriteIndex] = filtDerivative[0];
    historyTimestamps[historyWriteIndex] = timestamp;
    historyWriteIndex = (historyWriteIndex + 1) % HISTORY_BUFFER_SIZE;
    if (!historyInitialized && historyWriteIndex == 0) {
        historyInitialized = true;
    }

    // Store current sample into CSV buffer (flags zeroed; set retroactively at correct positions)
    CsvLine& cl = csvBuf[numSamp % CSV_BUF_SIZE];
    cl.numSamp = numSamp;
    cl.timestamp = timestamp;
    cl.filteredSample = filteredSample[0];
    cl.peakFlag = 0;
    cl.startFlag = 0;
    cl.endFlag = 0;
    cl.dicroticNotchFlag = 0;
    cl.rawDeriv = rawDeriv;
    cl.blDiff = bl_diff_history[0];

#if DEBUG == 1
    if (filtDerivative[0] < diagMinDeriv) diagMinDeriv = filtDerivative[0];
    if (filtDerivative[0] > diagMaxDeriv) diagMaxDeriv = filtDerivative[0];
#endif

    if (filtDerivative[0] > 0) filtDerivative[0] = 0;

    bool pulse_completed = false;
    const char* csvEvent = "";

    switch (procState) {
        case INIT_PPG:
            if (filtDerivative[0] <= PPG_DER_THRESHOLD && filtDerivative[1] > PPG_DER_THRESHOLD) {
                currentMaxDiff = filtDerivative[0];
                indMaxDiff = numSamp;
                candidatePulseWidth = 1;
                currentMaxSlopeVal = filteredSample[0];
                procState = PEAK_CANDIDATE_PPG;
                csvEvent = "SLOPE_CROSS";
            }
        break;

        case SEARCH_PEAK_PPG:
            if (heartbeat && filtDerivative[0] >= 0.0 && filtDerivative[1] < 0.0) {
                postZeroCrossInd = numSamp;
                pulseEndIndices[numPulseEnds % MAX_ZERO_CROSSINGS] = postZeroCrossInd;
                pulseEndValues[numPulseEnds % MAX_ZERO_CROSSINGS] = filteredSample[0];
                if (numPulseEnds < MAX_ZERO_CROSSINGS) numPulseEnds++;

                currentFeatures.pulse_endt = historyTimestamps[(historyWriteIndex - 1 + HISTORY_BUFFER_SIZE) % HISTORY_BUFFER_SIZE];

                csvBuf[numSamp % CSV_BUF_SIZE].endFlag = 100000;

                heartbeat = false;
                //pulse_completed = true;
                procState = DN_SEARCH;
                dn_search_count = 0;
                dn_max_deriv = 0;
                csvEvent = "PEAK_END";
        } 
        // Detect maximum slope
        if (filtDerivative[0] <= PPG_DER_THRESHOLD && filtDerivative[1] >= PPG_DER_THRESHOLD) {
                indMaxDiff = numSamp;
                currentMaxDiff = filtDerivative[0];
                currentMaxSlopeVal = filteredSample[0];
                candidatePulseWidth = 1;
                procState = PEAK_CANDIDATE_PPG;
                csvEvent = "SLOPE_CROSS";
        }
        break;
        
        case PEAK_CANDIDATE_PPG:
            if (filtDerivative[0] <= PPG_DER_THRESHOLD) {
                candidatePulseWidth++;
                if (filtDerivative[0] <= currentMaxDiff) {
                    currentMaxDiff = filtDerivative[0];
                    currentMaxSlopeVal = filteredSample[0];
                    indMaxDiff = numSamp;
                }
            } else {
                if (candidatePulseWidth >= 3) {
                    // Check if at least minimum number of samples have passed since last maxDiff or if first detected max diff
                    if(skip_peak) { skip_peak = false; return; }
                    uint32_t timeSinceLastMaxDiff= indMaxDiff - lastindMaxDiff;
                    if (timeSinceLastMaxDiff >= MIN_PEAK_INTERVAL_SAMPLES || lastindMaxDiff == 0) {
                        csvEvent = "PEAK_START";
                        peakFlag = 100000;   // Only mark accepted peaks (rejects dicrotic notch ~8 samples later)
                        int startIndex = indMaxDiff;
                        int samplesAgoStart = 0;

                        for (int i = 0; i < 50; i++) {
                            int histIdx = (historyWriteIndex - i - 1 + HISTORY_BUFFER_SIZE) % HISTORY_BUFFER_SIZE;
                            if (derivativeHistory[histIdx] >= 0.0) {
                                samplesAgoStart = i;
                                startIndex = numSamp - i;
                                pulseStartVal = filteredHistory[histIdx];
                                break;
                            }
                            
                        }
                        

                        preZeroCrossInd = startIndex;
                        pulseStartIndices[numPulseStarts % MAX_ZERO_CROSSINGS] = preZeroCrossInd;
                        pulseStartValues[numPulseStarts % MAX_ZERO_CROSSINGS] = pulseStartVal;

                        if (numPulseStarts < MAX_ZERO_CROSSINGS) numPulseStarts++;

                        uint64_t pulseStartTime = historyTimestamps[(historyWriteIndex - samplesAgoStart - 1 + HISTORY_BUFFER_SIZE) % HISTORY_BUFFER_SIZE];
                        currentFeatures.pulse_st = pulseStartTime;
                        currentFeatures.baseline = pulseStartVal;

                        uint64_t rr_timestamp = 0;
                        uint32_t rr_samples = 0;
                        if (lastPulseStartTime != 0) {
                            rr_timestamp = currentFeatures.pulse_st - lastPulseStartTime;
                            rr_samples = startIndex - lastPulseStartIndex;
                            currentFeatures.ppg_rr_int = rr_timestamp;
                        }

                        lastPulseStartTime = pulseStartTime;
                        lastPulseStartIndex = startIndex;

                        // Set flags on correct sample numbers (buffer allows delayed updahistoryTimestampste)
                        if (numSamp - indMaxDiff < CSV_BUF_SIZE)
                            csvBuf[indMaxDiff % CSV_BUF_SIZE].peakFlag = 100000;
                        if (numSamp - startIndex < CSV_BUF_SIZE)
                            csvBuf[startIndex % CSV_BUF_SIZE].startFlag = 100000;

                        int32_t samplesAgoMid = numSamp - indMaxDiff;
                        currentFeatures.pulse_midt = historyTimestamps[(historyWriteIndex - samplesAgoMid - 1 + HISTORY_BUFFER_SIZE) % HISTORY_BUFFER_SIZE];
                        
                        lastindMaxDiff = indMaxDiff;
                        heartbeat = true;
                        //features_ready = true;
                        if (rr_timestamp > 0) {
                            //Serial.printf("PROCESSING: [%s] PPG Peak -> BPM(ts): %.2f\n",
                            //    label, 60000.0f / (float)rr_timestamp);
                        }
                    }
                        //     #if DEBUG == 1
                        //   // Serial.printf("[DEBUG][%s] Pulse Start at sample %d, Time: %llu ms\n", label, startIndex, pulseStartTime);
                        //   // Serial.printf("[DEBUG][%s] Pulse Mid   at sample %d, Time: %llu ms\n", label, indMaxDiff, currentPulseMidTime);
                        
                        //     #endif
                        
                   
                }
                procState = SEARCH_PEAK_PPG;
            }
        break;

        case UNSTABLE_PPG:
            /* Put device into this state before going to sleep, or if signal quality bad */
            unstable_good_count = 0;
            for(int i = 0; i < 5; i++){
                if(bl_diff_history[i] < BASELINE_UNSTABLE_THRESH_PPG){ // bl_diff_hist already abs
                    unstable_good_count++;
                }
            }
            if(unstable_good_count == 5){
                procState = prevProcState; // Go back to previous state
                skip_peak = true;
            } else {
                // Serial.printf("UNSTABLE PPG!\n");
                procState = UNSTABLE_PPG;
            }
        break;
        case DN_SEARCH:
            dn_search_count++;
            // if (rawDeriv > dn_max_deriv)
            //     dn_max_deriv = rawDeriv;

            if (dn_search_count <= DN_SEARCH_MAX_SAMPLES) {
                if (dn_search_count >= 15 && filtDerivative[0] < 0.0 && filtDerivative[1] >= 0.0) {
                    dicroticNotchIdx = numSamp;
                    currentFeatures.dn_time = timestamp;
                    dicroticNotchFlag = 50000;
                    csvBuf[numSamp % CSV_BUF_SIZE].dicroticNotchFlag = 50000;
                    pulse_completed = true;
                    procState = SEARCH_PEAK_PPG;
                }
            } else {
                procState = SEARCH_PEAK_PPG;
            }
        break;
        
    } 
    if (pulse_completed && numPulseStarts > 0 && numPulseEnds > 0) {
        // Calculate pulse width from start to end
        currentFeatures.pulse_width = (currentFeatures.pulse_endt - currentFeatures.pulse_st);
        currentFeatures.pulse_height = (int64_t)(pulseStartVal);
        currentFeatures.ppg_hr = (currentFeatures.ppg_rr_int > 0)
            ? (int32_t)(60000ULL / currentFeatures.ppg_rr_int) : 0;
       // Serial.printf("Pulse height: %llu\n", currentFeatures.pulse_height);
        
        // save features to feature buffers:
        uint8_t index = featureWriteIndex % MAX_FEATURE_BUFFER;
        pulseWidths[index] = currentFeatures.pulse_width;
        pulseStartIndices[index] = currentFeatures.pulse_st;
        pulseStartValues[index] = currentFeatures.pulse_height;
        pulseEndIndices[index] = currentFeatures.pulse_endt;
        pulseMid[index] = currentFeatures.pulse_midt;
        dicroticNotch[index] = currentFeatures.dn_time;
        rrIntervals[index] = currentFeatures.ppg_rr_int;

        featureWriteIndex = (featureWriteIndex + 1 ) % MAX_FEATURE_BUFFER;
        if (numFeatures < MAX_FEATURE_BUFFER) {
            numFeatures++;
        }

        if (numFeatures == MAX_FEATURE_BUFFER && featureWriteIndex == 0) {
            numFeatures = 0;
            //sendFeatures();
        }

        features_ready = true; // Signal ready to send features (heartbeat completed)

        // Per-wavelength handling when features are ready
        if (strcmp(label, "950nm") == 0) {
            // 950nm features ready - add wavelength-specific logic here
        } else if (strcmp(label, "810nm") == 0) {
            // 810nm features ready - add wavelength-specific logic here
        } else if (strcmp(label, "670nm") == 0) {
            // 670nm features ready - add wavelength-specific logic here
        }

        // Real-time feature print (one line per completed pulse)
        // Serial.printf("[PPG][%s] HR=%ld RR=%llu ms w=%llu h=%lld\n",
        //               label, (long)currentFeatures.ppg_hr, (unsigned long long)currentFeatures.ppg_rr_int,
        //               (unsigned long long)currentFeatures.pulse_width, (long long)currentFeatures.pulse_height);

        // Debug print for completed pulse if debug mode is feature
        #if DEBUG == 1
        
            
              //  Serial.printf("[DEBUG][%s] Pulse completed - Start: %llu ms, Mid: %llu ms, End: %llu ms, Width: %llu ms, Height: %lld, RR Interval: %llu ms\n", 
              //                  label, currentFeatures.pulse_st, currentFeatures.pulse_midt, currentFeatures.pulse_endt, currentFeatures.pulse_width, currentFeatures.pulse_height, 
              //                  currentFeatures.ppg_rr_int);
            
        
        #endif

        // Reset flag
        pulse_completed = false;
    }     

#if PPG_CSV_LOG
    {
       int wavelength = atoi(label);
       if (wavelength == 950 && numSamp >= CSV_OUTPUT_DELAY) {
           uint32_t outSamp = numSamp - CSV_OUTPUT_DELAY;
           CsvLine& out = csvBuf[outSamp % CSV_BUF_SIZE];
           Serial.printf("%d,%u,%llu,%.4f,%d,%d,%d,%d,%.4f,%u\n",
               wavelength, out.numSamp, out.timestamp, out.filteredSample,
               out.peakFlag, out.startFlag, out.endFlag, out.dicroticNotchFlag,
               out.rawDeriv, out.blDiff);
       }
    }
#endif
}
