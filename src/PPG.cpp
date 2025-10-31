<<<<<<< HEAD
#include "../lib/PPG.h"
#include <Arduino.h>
#include <HardwareSerial.h>



PPG::PPG() : {}


void PPG::begin() {
    

    
    // DEBUGGING ----------------------------------
    Serial.println("PPG module initialized.");
    // --------------------------------------------
}

void PPG::update() {
   // readSample();
    numSamp++;
    baselineUpdate();
    firFilter();
    detectPeak();
}

void PPG::readSample() {
    // read sample lol
    numSamp++;

    // DEBUGGING (every 50 samples) --------------
    if (numSamp % 50 == 0) {
        Serial.print("[DEBUG] Sample #: ");
        Serial.println(numSamp);
    }
    //  ------------------------------------------
}

/*
void PPG::baselineUpdate() {
sumBaseline += float(rawSample);
baselineCount++;
if (baselineCount >= baselineWindow) {
    baseline = sumBaseline / baselineWindow;
    sumBaseline = 0;
    baselineCount = 0;
    }
}
*/

void PPG::firFilter() {
    // shift history buffer
    for (int i = numCoefficients - 1; i > 0; i--) {
        history[i] = history[i - 1];
    }
    history[0] = rawSample - baseline;

    // shift filtered output
    for (int i = NA - 1; i > 0; i--) {
        filteredSample[i] = filteredSample[i - 1];
    }

    float sum = 0;
    for (int i = 0; i < numCoefficients; i++) {
        sum += B[i] * history[i];
    }
    filteredSample[0] = sum;

    if (!capturingWindow) {
    windowBuffer[windowIndex] = filteredSample[0];
    windowIndex = (windowIndex + 1) % WINDOW_SIZE;
    }

    // DEBUGGING (every 10 samples) ---------------
   // if (numSamp % 100 == 0) {
     //   Serial.print("[DEBUG] Filtered Sample: ");
       // Serial.println(filteredSample[0]);
       // Serial.print("[DEBUG] Window Index: ");
       // Serial.println(windowIndex);
   // }
    // --------------------------------------------
}


void PPG::detectPeak() {

    filtDerivative [1] = filtDerivative[0];
    filtDerivative[0] = filteredSample[0] - filteredSample[1];

    heartbeat = false;
    windowSend = false; 

    switch(procState) {
        case INIT_PPG:
            if (filtDerivative[0] < PPG_DER_THRESHOLD) {
                procState = SEARCH_PEAK_PPG;
                currentMaxDiff = filtDerivative[0];
                indMaxDiff = numSamp;
            }
        break;

        case SEARCH_PEAK_PPG:
            if (filtDerivative[0] <= PPG_DER_THRESHOLD && filtDerivative[1] > PPG_DER_THRESHOLD) {
                indMaxDiff = numSamp;
                currentMaxDiff = filtDerivative[0];
                candidatePulseWidth = 1;  
                procState = PEAK_CANDIDATE_PPG;  
            }
        break;
        
        case PEAK_CANDIDATE_PPG:
            if (filtDerivative[0] < PPG_DER_THRESHOLD) {
                candidatePulseWidth++;
                if (filtDerivative[0] <= currentMaxDiff) {
                    currentMaxDiff = filtDerivative[0];
                    indMaxDiff = numSamp;
                }
            } else {
                if (candidatePulseWidth >= 2) {
                    RRinterval = (indMaxDiff - lastindMaxDiff) * fsInterval;
                    lastindMaxDiff = indMaxDiff;
                    heartbeat = true;

                    // DEBUGGING: PEAK FOUND -----------------------
                    Serial.println("----[DEBUG] R-Peak detected!!!----");
                    Serial.print(" Sample #: "); Serial.print(numSamp);
                    Serial.print("Index of Max Diff:"); Serial.println(indMaxDiff);
                    Serial.print("RR Interval (ms): "); Serial.println(RRinterval);
                    Serial.println("-----------------------------");
                    // --------------------------------------------
                    capturePeakWindow();

                }
                procState = SEARCH_PEAK_PPG;
            }
        break;
    }      
}

void PPG::capturePeakWindow() {
    if (windowSend) return;  // prevent overlap

     capturingWindow = true;    // pause new writes during copy

    // DEBUGGING ----------------------------------
    Serial.println("[DEBUG] Capturing 250-sample window...");
    // --------------------------------------------

    // Get index of the last valid sample (the current sample at peak)
    int32_t peakIndex = (int32_t)(windowIndex - 1);
    if (peakIndex < 0) peakIndex += WINDOW_SIZE;
    
    // DEBUGGING ----------------------------------
    Serial.print("[DEBUG] Peak Index in Circular Buffer: ");
    Serial.println(peakIndex);
    // --------------------------------------------

    // Fill the window around the detected peak
    for (uint16_t i = 0; i < WINDOW_SIZE; i++) {
        int32_t offset = i - PRE_PEAK;  // negative before, positive after
        int32_t idx = peakIndex + offset;

        // Wrap around the circular buffer
        if (idx < 0) idx += WINDOW_SIZE;
        else if (idx >= WINDOW_SIZE) idx -= WINDOW_SIZE;

        peakWindow[i] = windowBuffer[idx];
    }

    // DEBUGGING ----------------------------------
    Serial.print("[DEBUG] Center sample (index ");
    Serial.print(PRE_PEAK);
    Serial.print("): ");
    Serial.println(peakWindow[PRE_PEAK], 4);
    // --------------------------------------------

    capturingWindow = false;    // resume writes
    windowSend = true;
}


bool PPG::getPeakWindow(float* buffer) {
    if(!windowSend) return false;
    for(uint16_t i=0; i<WINDOW_SIZE; i++){
        buffer[i] = peakWindow[i];
    }
    windowSend = false; // clear after reading
    return true;
}



// Getters
//int32_t ECG::getRawSample() { return rawSample; }
float PPG::getFilteredSample() { return filteredSample[0]; }
uint16_t PPG::getInterval() { return RRinterval; }
bool PPG::peakDetected() { return heartbeat; }
=======
#include "../lib/PPG.h"
#include <Arduino.h>
#include <HardwareSerial.h>



PPG::PPG() : {}


void PPG::begin() {
    

    
    // DEBUGGING ----------------------------------
    Serial.println("PPG module initialized.");
    // --------------------------------------------
}

void PPG::update() {
   // readSample();
    numSamp++;
    baselineUpdate();
    firFilter();
    detectPeak();
}

void PPG::readSample() {
    // read sample lol
    numSamp++;

    // DEBUGGING (every 50 samples) --------------
    if (numSamp % 50 == 0) {
        Serial.print("[DEBUG] Sample #: ");
        Serial.println(numSamp);
    }
    //  ------------------------------------------
}

/*
void PPG::baselineUpdate() {
sumBaseline += float(rawSample);
baselineCount++;
if (baselineCount >= baselineWindow) {
    baseline = sumBaseline / baselineWindow;
    sumBaseline = 0;
    baselineCount = 0;
    }
}
*/

void PPG::firFilter() {
    // shift history buffer
    for (int i = numCoefficients - 1; i > 0; i--) {
        history[i] = history[i - 1];
    }
    history[0] = rawSample - baseline;

    // shift filtered output
    for (int i = NA - 1; i > 0; i--) {
        filteredSample[i] = filteredSample[i - 1];
    }

    float sum = 0;
    for (int i = 0; i < numCoefficients; i++) {
        sum += B[i] * history[i];
    }
    filteredSample[0] = sum;

    if (!capturingWindow) {
    windowBuffer[windowIndex] = filteredSample[0];
    windowIndex = (windowIndex + 1) % WINDOW_SIZE;
    }

    // DEBUGGING (every 10 samples) ---------------
   // if (numSamp % 100 == 0) {
     //   Serial.print("[DEBUG] Filtered Sample: ");
       // Serial.println(filteredSample[0]);
       // Serial.print("[DEBUG] Window Index: ");
       // Serial.println(windowIndex);
   // }
    // --------------------------------------------
}


void PPG::detectPeak() {

    filtDerivative [1] = filtDerivative[0];
    filtDerivative[0] = filteredSample[0] - filteredSample[1];

    heartbeat = false;
    windowSend = false; 

    switch(procState) {
        case INIT_PPG:
            if (filtDerivative[0] < PPG_DER_THRESHOLD) {
                procState = SEARCH_PEAK_PPG;
                currentMaxDiff = filtDerivative[0];
                indMaxDiff = numSamp;
            }
        break;

        case SEARCH_PEAK_PPG:
            if (filtDerivative[0] <= PPG_DER_THRESHOLD && filtDerivative[1] > PPG_DER_THRESHOLD) {
                indMaxDiff = numSamp;
                currentMaxDiff = filtDerivative[0];
                candidatePulseWidth = 1;  
                procState = PEAK_CANDIDATE_PPG;  
            }
        break;
        
        case PEAK_CANDIDATE_PPG:
            if (filtDerivative[0] < PPG_DER_THRESHOLD) {
                candidatePulseWidth++;
                if (filtDerivative[0] <= currentMaxDiff) {
                    currentMaxDiff = filtDerivative[0];
                    indMaxDiff = numSamp;
                }
            } else {
                if (candidatePulseWidth >= 2) {
                    RRinterval = (indMaxDiff - lastindMaxDiff) * fsInterval;
                    lastindMaxDiff = indMaxDiff;
                    heartbeat = true;

                    // DEBUGGING: PEAK FOUND -----------------------
                    Serial.println("----[DEBUG] R-Peak detected!!!----");
                    Serial.print(" Sample #: "); Serial.print(numSamp);
                    Serial.print("Index of Max Diff:"); Serial.println(indMaxDiff);
                    Serial.print("RR Interval (ms): "); Serial.println(RRinterval);
                    Serial.println("-----------------------------");
                    // --------------------------------------------
                    capturePeakWindow();

                }
                procState = SEARCH_PEAK_PPG;
            }
        break;
    }      
}

void PPG::capturePeakWindow() {
    if (windowSend) return;  // prevent overlap

     capturingWindow = true;    // pause new writes during copy

    // DEBUGGING ----------------------------------
    Serial.println("[DEBUG] Capturing 250-sample window...");
    // --------------------------------------------

    // Get index of the last valid sample (the current sample at peak)
    int32_t peakIndex = (int32_t)(windowIndex - 1);
    if (peakIndex < 0) peakIndex += WINDOW_SIZE;
    
    // DEBUGGING ----------------------------------
    Serial.print("[DEBUG] Peak Index in Circular Buffer: ");
    Serial.println(peakIndex);
    // --------------------------------------------

    // Fill the window around the detected peak
    for (uint16_t i = 0; i < WINDOW_SIZE; i++) {
        int32_t offset = i - PRE_PEAK;  // negative before, positive after
        int32_t idx = peakIndex + offset;

        // Wrap around the circular buffer
        if (idx < 0) idx += WINDOW_SIZE;
        else if (idx >= WINDOW_SIZE) idx -= WINDOW_SIZE;

        peakWindow[i] = windowBuffer[idx];
    }

    // DEBUGGING ----------------------------------
    Serial.print("[DEBUG] Center sample (index ");
    Serial.print(PRE_PEAK);
    Serial.print("): ");
    Serial.println(peakWindow[PRE_PEAK], 4);
    // --------------------------------------------

    capturingWindow = false;    // resume writes
    windowSend = true;
}


bool PPG::getPeakWindow(float* buffer) {
    if(!windowSend) return false;
    for(uint16_t i=0; i<WINDOW_SIZE; i++){
        buffer[i] = peakWindow[i];
    }
    windowSend = false; // clear after reading
    return true;
}



// Getters
//int32_t ECG::getRawSample() { return rawSample; }
float PPG::getFilteredSample() { return filteredSample[0]; }
uint16_t PPG::getInterval() { return RRinterval; }
bool PPG::peakDetected() { return heartbeat; }
>>>>>>> c6d663114ff7b314052f240d2faa7f95ef0942a0
