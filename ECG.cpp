#include "ECG.h"

ECG::ECG(uint8_t drdyPin) : _drdyPin(drdyPin) {}

void ECG::begin() {
    // initializion code for ECG module
}


void ECG::update() {
    readSample();
    baselineUpdate();
    firFilter();
    detectRPeak();
}

void ECG::readSample() {
    // read sample lol
    numSamp++;
}

void ECG::baselineUpdate() {
sumBaseline += float(rawSample);
baselineCount++;
if (baselineCount >= baselineWindow) {
    baseline = sumBaseline / baselineWindow;
    sumBaseline = 0;
    baselineCount = 0;
    }
}

void ECG::firFilter() {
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

    windowBuffer[windowIndex] = filteredSample[0];
    windowIndex = (windowIndex + 1) % WINDOW_SIZE;
}


void ECG::detectRPeak() {

    filtDerivative [1] = filtDerivative[0];
    filtDerivative[0] = filteredSample[0] - filteredSample[1];

    heartbeat = false;
    windowSend = false; 

    switch(procState) {
        case INIT_ECG:
            if (filtDerivative[0] < ECG_DER_THRESHOLD) {
                procState = SEARCH_PEAK_ECG;
                currentMaxDiff = filtDerivative[0];
                indMaxDiff = numSamp;
            }
        break;

        case SEARCH_PEAK_ECG:
            if (filtDerivative[0] <= ECG_DER_THRESHOLD && filtDerivative[1] > ECG_DER_THRESHOLD) {
                indMaxDiff = numSamp;
                currentMaxDiff = filtDerivative[0];
                candidatePulseWidth = 1;  
                procState = PEAK_CANDIDATE_ECG;  
            }
        break;
        
        case PEAK_CANDIDATE_ECG:
            if (filtDerivative[0] < ECG_DER_THRESHOLD) {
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

                    capturePeakWindow();
                }
                procState = SEARCH_PEAK_ECG;
            }
        break;
    }      
}

void ECG::capturePeakWindow() {
    if (windowSend) return;  // prevent overlap

    // Get index of the last valid sample (the current sample at peak)
    int32_t peakIndex = (int32_t)(windowIndex - 1);
    if (peakIndex < 0) peakIndex += WINDOW_SIZE;

    // Fill the window around the detected peak
    for (uint16_t i = 0; i < WINDOW_SIZE; i++) {
        int32_t offset = i - PRE_PEAK;  // negative before, positive after
        int32_t idx = peakIndex + offset;

        // Wrap around the circular buffer
        if (idx < 0) idx += WINDOW_SIZE;
        else if (idx >= WINDOW_SIZE) idx -= WINDOW_SIZE;

        peakWindow[i] = windowBuffer[idx];
    }

    windowSend = true;
}


bool ECG::getPeakWindow(float* buffer) {
    if(!windowSend) return false;
    for(uint16_t i=0; i<WINDOW_SIZE; i++){
        buffer[i] = peakWindow[i];
    }
    windowSend = false; // clear after reading
    return true;
}



// Getters
int32_t ECG::getRawSample() { return rawSample; }
float ECG::getFilteredSample() { return filteredSample[0]; }
uint16_t ECG::getRRInterval() { return RRinterval; }
bool ECG::RpeakDetected() { return heartbeat; }
