#include "../lib/PPG.h"
#include <Arduino.h>
#include <Wire.h>

extern char ppg_config; // From main.cpp -> tells what PPG configuration we are using (for testing ideal config)
extern SemaphoreHandle_t i2c_lock;

    float current_sample = 0;
    bool full = false;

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


    testMaxDiff = 0;
    testPeak = 0;
    testEnd = 0;
    filtIndex = 0;
}

void PPG::update(float input) {
    lpFilter(input);   // Apply low-pass filter
    numSamp++;
    timestamp = (uint64_t)numSamp * 1000ULL / (uint64_t)fs;
    update_baseline();
    detectPeak();  // Detect peaks in filtered signal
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

    // Write current sample data into circular history buffers (before clamping derivative)
    filteredHistory[historyWriteIndex] = filteredSample[0];
    derivativeHistory[historyWriteIndex] = filtDerivative[0];
    historyTimestamps[historyWriteIndex] = timestamp;
    historyWriteIndex = (historyWriteIndex + 1) % HISTORY_BUFFER_SIZE;
    if (!historyInitialized && historyWriteIndex == 0) {
        historyInitialized = true;
    }

    // Periodic derivative diagnostic (every 100 samples = 1 sec at 100Hz)
    // #if DEBUG == 1
    // if (filtDerivative[0] < diagMinDeriv) diagMinDeriv = filtDerivative[0];
    // if (filtDerivative[0] > diagMaxDeriv) diagMaxDeriv = filtDerivative[0];
    //     const char* stateStr = (procState == INIT_PPG) ? "INIT" :
    //                            (procState == SEARCH_PEAK_PPG) ? "SEARCH_PEAK" :
    //                            (procState == PEAK_CANDIDATE_PPG) ? "PEAK_CANDIDATE" : "UNKNOWN";
    //     Serial.printf("[DIAG][%s] n=%u | deriv range [%.2f, %.2f] | threshold=%.2f | state=%s | filt=%.2f\n",
    //         label, numSamp, diagMinDeriv, diagMaxDeriv, PPG_DER_THRESHOLD, stateStr, filteredSample[0]);
    //     diagMinDeriv = 0;
    //     diagMaxDeriv = 0;
    // #endif

    // set all positive derivatives to 0
    if (filtDerivative[0] > 0) {
       filtDerivative[0] = 0;       
    }
    
    windowSend = false; 
    bool pulse_completed = false;

    switch(procState) {
        case INIT_PPG:
            if (filtDerivative[0] <= PPG_DER_THRESHOLD && filtDerivative[1] > PPG_DER_THRESHOLD) {
                currentMaxDiff = filtDerivative[0];
                indMaxDiff = numSamp;
                candidatePulseWidth = 1;
                currentMaxSlopeVal = filteredSample[0];
                procState = PEAK_CANDIDATE_PPG;
            }
        break;

        case SEARCH_PEAK_PPG:
        // Detect Pulse End 
        if (heartbeat && filtDerivative[0] >= 0.0 && filtDerivative[1] < 0.0)  {
                
                postZeroCrossInd = numSamp;
                pulseEndIndices[numPulseEnds % MAX_ZERO_CROSSINGS] = postZeroCrossInd;
                pulseEndValues[numPulseEnds % MAX_ZERO_CROSSINGS] = filteredSample[0];
                if (numPulseEnds < MAX_ZERO_CROSSINGS) {
                    numPulseEnds++;
                }
                
                testEnd = 10000;
                uint64_t pulseEndTime = historyTimestamps[(historyWriteIndex - 1 + HISTORY_BUFFER_SIZE) % HISTORY_BUFFER_SIZE];
                currentFeatures.pulse_endt = pulseEndTime;
                
                #if DEBUG == 1
                       // Serial.printf("[DEBUG][%s] Pulse End detected at postZeroCrossIndex: %d, End Time: %llu ms\n", label, postZeroCrossInd, pulseEndTime);      
                #endif

                heartbeat = false;
                pulse_completed = true;
        } 
        // Detect maximum slope
        if (filtDerivative[0] <= PPG_DER_THRESHOLD && filtDerivative[1] >= PPG_DER_THRESHOLD) {
                indMaxDiff = numSamp;
                currentMaxDiff = filtDerivative[0];
                currentMaxSlopeVal = filteredSample[0];
                candidatePulseWidth = 1;
                procState = PEAK_CANDIDATE_PPG;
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
                if (candidatePulseWidth >= 4) {
                    // Check if at least minimum number of samples have passed since last maxDiff or if first detected max diff
                    if(skip_peak) { skip_peak = false; return; }
                    uint32_t timeSinceLastMaxDiff= indMaxDiff - lastindMaxDiff;
                    if (timeSinceLastMaxDiff >= MIN_PEAK_INTERVAL_SAMPLES || lastindMaxDiff == 0) {
                            maxDiff = currentMaxDiff;
                            testMaxDiff = 10000;
                            int startIndex = indMaxDiff;
                            int samplesAgoStart = 0;
                            
                            for (int i = 0; i < 50; i++) {      // search around 50ish samples back
                                int histIdx = (historyWriteIndex - i - 1 + HISTORY_BUFFER_SIZE) % HISTORY_BUFFER_SIZE;
                                if (derivativeHistory[histIdx] >= 0.0) {
                                    samplesAgoStart = i;
                                    startIndex = numSamp - i;
                                    pulseStartVal = filteredHistory[histIdx];
                                    break;
                                }
                            }
                            
                            preZeroCrossInd = startIndex;
                            testPeak = 10000;
                            pulseStartIndices[numPulseStarts % MAX_ZERO_CROSSINGS] = preZeroCrossInd;
                            pulseStartValues[numPulseStarts % MAX_ZERO_CROSSINGS] = pulseStartVal;
                            if (numPulseStarts < MAX_ZERO_CROSSINGS) numPulseStarts++;
                            
                            // Calculate and save pulse start time
                            uint64_t pulseStartTime = historyTimestamps[(historyWriteIndex - samplesAgoStart - 1 + HISTORY_BUFFER_SIZE) % HISTORY_BUFFER_SIZE];
                            currentFeatures.pulse_st = pulseStartTime;
                            
                            // RR interval from timestamps
                            uint64_t rr_timestamp = 0;
                            uint32_t rr_samples = 0;
                            uint64_t rr_from_samples = 0;
                            if (lastPulseStartTime != 0) {
                                rr_timestamp = currentFeatures.pulse_st - lastPulseStartTime;
                                rr_samples = startIndex - lastPulseStartIndex;
                                rr_from_samples = (uint64_t)rr_samples * 1000ULL / (uint64_t)fs;
                                currentFeatures.ppg_rr_int = rr_timestamp;
                            }
                            lastPulseStartTime = pulseStartTime;
                            lastPulseStartIndex = startIndex;

                            // Calculate pulse mid time (timestamp at max slope)
                            int32_t samplesAgoMid = numSamp - indMaxDiff;
                            uint64_t currentPulseMidTime = historyTimestamps[(historyWriteIndex - samplesAgoMid - 1 + HISTORY_BUFFER_SIZE) % HISTORY_BUFFER_SIZE];
                            currentFeatures.pulse_midt = currentPulseMidTime;
                            lastindMaxDiff = indMaxDiff;

                            // flag 
                            heartbeat = true;

                          
                        
                            // Circular buffer: overwrite old entries when full
                            slopeIndices[numSlopes % MAX_SLOPE_BUFFER] = indMaxDiff;
                            slopeValues[numSlopes % MAX_SLOPE_BUFFER] = currentMaxSlopeVal;
                            if (numSlopes < MAX_SLOPE_BUFFER) {
                                numSlopes++;
                            }
                            #if DEBUG == 1
                          // Serial.printf("[DEBUG][%s] Pulse Start at sample %d, Time: %llu ms\n", label, startIndex, pulseStartTime);
                          // Serial.printf("[DEBUG][%s] Pulse Mid   at sample %d, Time: %llu ms\n", label, indMaxDiff, currentPulseMidTime);
                            if (rr_timestamp > 0) {
                               Serial.printf("[%s] RR (timestamp): %llu ms | RR (samples): %u samp = %llu ms | BPM(ts): %.2f | BPM(samp): %.2f\n",
                                   label, rr_timestamp, rr_samples, rr_from_samples,
                                   60000.0f / (float)rr_timestamp,
                                   60000.0f / (float)rr_from_samples);
                            }
                            #endif
                        
                   }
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
                Serial.printf("UNSTABLE PPG!\n");
                procState = UNSTABLE_PPG;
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
        rrIntervals[index] = currentFeatures.ppg_rr_int;

        featureWriteIndex = (featureWriteIndex + 1 ) % MAX_FEATURE_BUFFER;
        if (numFeatures < MAX_FEATURE_BUFFER) {
            numFeatures++;
        }

        if (numFeatures == MAX_FEATURE_BUFFER && featureWriteIndex == 0) {
            numFeatures = 0;
            //sendFeatures();
        }

        features_ready = true; // Signal ready to send features
        
        // Debug print for completed pulse if debug mode is feature
        #if DEBUG == 1
        
            
              //  Serial.printf("[DEBUG][%s] Pulse completed - Start: %llu ms, Mid: %llu ms, End: %llu ms, Width: %llu ms, Height: %lld, RR Interval: %llu ms\n", 
              //                  label, currentFeatures.pulse_st, currentFeatures.pulse_midt, currentFeatures.pulse_endt, currentFeatures.pulse_width, currentFeatures.pulse_height, 
              //                  currentFeatures.ppg_rr_int);
            
        
        #endif

        // Reset flag
        pulse_completed = false;
    }     
}


void PPG::capturePeakWindow() {
    if (windowSend || !historyInitialized) return;  // prevent overlap

    capturingWindow = true;
         // pause new writes during copy

    // Get index of the last valid sample (the current sample at peak)
    
    int32_t samplesAgo = numSamp - indMaxDiff;
    int32_t peakIndex = (int32_t)(windowIndex - samplesAgo - 1);
    if (peakIndex < 0) peakIndex += WINDOW_SIZE;
    
    // DEBUGGING ----------------------------------
    Serial.print("[DEBUG] Peak Index in Circular Buffer: ");
    Serial.println(peakIndex);
    // --------------------------------------------

    // Fill the window around the detected peak
    for (uint16_t i = 0; i < WINDOW_SIZE; i++) {
    int32_t offset = i - PRE_PEAK;  // negative before, positive after
    int32_t idx = peakIndex + offset;
    peakWindow[i] = windowBuffer[idx];
}

    // DEBUGGING ----------------------------------
    Serial.print("[DEBUG] Center sample (index ");
    Serial.print(PRE_PEAK);
    Serial.print("): ");
    Serial.println(peakWindow[PRE_PEAK], 4);
    // --------------------------------------------

    if (!fullWindowReady) {
        if (fiveSecIndex + WINDOW_SIZE <= 1250) {
            for (uint16_t i = 0; i < WINDOW_SIZE; i++) {
                fiveSecWindow[fiveSecIndex + i] = peakWindow[i];
            }
            fiveSecIndex += WINDOW_SIZE;
        }

        if (fiveSecIndex + WINDOW_SIZE > 1250) {
            fullWindowReady = true;
            Serial.println("[BATCH] Large Buffer Full! Ready to read.");
            sendWindow();
        }
    }


    capturingWindow = false;    // resume writes
    windowSend = true;
}


bool PPG::getPeakWindow(float* buffer) {
    if(!fullWindowReady) return false;
    for(uint16_t i=0; i < 1250; i++){
        buffer[i] = fiveSecWindow[i];
    }
    fullWindowReady = false;
    fiveSecIndex = 0;
    Serial.println("[BATCH] Buffer Read and Reset.");
    return true;
}

