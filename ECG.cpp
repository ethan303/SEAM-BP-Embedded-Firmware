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
    hist[0] = rawSample - baseline;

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
            } else if (filtDerivative[0] < currentMaxDiff) { 

}