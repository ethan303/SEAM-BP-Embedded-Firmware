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
    for(int i = 99; i > 0; i--){ // shift transmit buffer
        transmit_buffer[i] = transmit_buffer[i - 1];
    }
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
    
    transmit_buffer[0] = filteredSample[0];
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
                csvEvent = "THRESH_CROSS";
            }
        break;

        case SEARCH_PEAK_PPG:
            // systolic peak
            if (heartbeat && filtDerivative[0] >= 0.0 && filtDerivative[1] < 0.0) {
                pulse_max = filteredSample[0];
                

                pulse_height =  (uint64_t)lastPulseStartVal - pulse_max;
                heartbeat = false;
                procState = DN_SEARCH;
                dn_search_count = 0;
                csvEvent = "PULSE_MAX";         
            } 
        // Detect maximum slope
        if (filtDerivative[0] <= PPG_DER_THRESHOLD && filtDerivative[1] >= PPG_DER_THRESHOLD) {
                indMaxDiff = numSamp;
                currentMaxDiff = filtDerivative[0];
                currentMaxSlopeVal = filteredSample[0];
                candidatePulseWidth = 1;
                procState = PEAK_CANDIDATE_PPG;
                csvEvent = "THRESH_CROSS";
        }
        break;
        
        case PEAK_CANDIDATE_PPG:
            if (filtDerivative[0] <= PPG_DER_THRESHOLD) {       // peak of pulse n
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
                    uint32_t timeSinceLastMaxDiff = indMaxDiff - lastindMaxDiff;
                    if (timeSinceLastMaxDiff >= MIN_PEAK_INTERVAL_SAMPLES || lastindMaxDiff == 0) {
                        csvEvent = "MAX_DERIVATIVE";
                        peakFlag = 100000;
                       //Serial.printf("PROCESSING: [PPG] - Peak found!\n");
                        int startIndex = indMaxDiff;
                        int samplesAgoStart = 0;

                        for (int i = 0; i < 50; i++) {
                            int histIdx = (historyWriteIndex - i - 1 + HISTORY_BUFFER_SIZE) % HISTORY_BUFFER_SIZE;
                            if (derivativeHistory[histIdx] >= 0.0) {
                                samplesAgoStart = i;
                                startIndex = numSamp - i;
                                pulseStartVal = filteredHistory[histIdx];   // start val for pulse n
                                break;
                            }
                        }

                        pulseStartTime = historyTimestamps[(historyWriteIndex - samplesAgoStart - 1 + HISTORY_BUFFER_SIZE) % HISTORY_BUFFER_SIZE];
                        // Complete PREVIOUS pulse: end = this pulse's start
                        // pulse width = pulse start(n) - pulse start(n-1), width for pulse n-1
                        if (lastPulseStartTime != 0) {
                            pulse_width = pulseStartTime - lastPulseStartTime;
                            if (numSamp - startIndex < CSV_BUF_SIZE)
                                csvBuf[startIndex % CSV_BUF_SIZE].endFlag = 100000;     // end for pulse n-1
                            collectFeatures();  // features for pulse n - 1
                        }

                        // Update for NEW pulse
                        preZeroCrossInd = startIndex;
                        if (numPulseStarts < MAX_ZERO_CROSSINGS) numPulseStarts++;

                        prev_pulse_st = pulse_st;   // start time for pulse n - 1
                        pulse_st = pulseStartTime;  // start time for pulse n 
                        //currentFeatures.baseline_amplitude = pulseStartVal;

                        lastPulseStartTime = pulseStartTime;    
                        lastPulseStartIndex = startIndex;
                        lastPulseStartVal = pulseStartVal;

                        if (numSamp - indMaxDiff < CSV_BUF_SIZE)
                            csvBuf[indMaxDiff % CSV_BUF_SIZE].peakFlag = 100000;
                        if (numSamp - startIndex < CSV_BUF_SIZE)
                            csvBuf[startIndex % CSV_BUF_SIZE].startFlag = 100000;

                        int32_t samplesAgoMid = numSamp - indMaxDiff;
                        prev_pulse_midt = pulse_midt;   // mid time for pulse n - 1
                        pulse_midt = historyTimestamps[(historyWriteIndex - samplesAgoMid - 1 + HISTORY_BUFFER_SIZE) % HISTORY_BUFFER_SIZE];    
                        // mid time for pulse n 

                        lastindMaxDiff = indMaxDiff;
                        heartbeat = true;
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
                // Serial.printf("UNSTABLE PPG!\n");
                procState = UNSTABLE_PPG;
            }
        break;
        case DN_SEARCH:
            dn_search_count++;
            if (dn_search_count <= DN_SEARCH_MAX_SAMPLES) {
                if (dn_search_count >= 8 && filtDerivative[0] < 0.0 && filtDerivative[1] >= 0.0) {
                    dicroticNotchIdx = numSamp;
                    currentFeatures.dn_time = timestamp - pulseStartTime;
                    dicroticNotchFlag = 50000;
                    csvBuf[numSamp % CSV_BUF_SIZE].dicroticNotchFlag = 50000;
                    procState = SEARCH_PEAK_PPG;
                }
            } else {
                procState = SEARCH_PEAK_PPG;
            }
        break;
        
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

void PPG::collectFeatures() {
    currentFeatures.pulse_height = (uint64_t)abs((int64_t)pulse_height);
    currentFeatures.pulse_width_ms = pulse_width;
    currentFeatures.baseline_amplitude = (uint32_t)lastPulseStartVal;
    features_ready = true;
    // int wavelength = atoi(label);
    // Serial.printf("[%d] features ready.\n", wavelength);
}
