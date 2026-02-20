#include "../lib/PPG.h"
#include "../lib/definitions.h"
#include <Arduino.h>
#include <stdlib.h>

//
int peakFlag = 0;
//int startFlag = 0;

void PPG::update(float input) {
    lpFilter(input);
    numSamp++;
    timestamp = (uint64_t)numSamp * 1000ULL / (uint64_t)fs;
    detectPeak();
}

PPG::PPG() : PPG("PPG") {}

PPG::PPG(const char* name) : label(name) {
    for (int i = 0; i < NB; i++) {
        lp_history[i] = 0;
        filteredSample[i] = 0;
    }
    for (int i = 0; i < NA; i++) {
        filtDerivative[i] = 0;
    }

    for (int i = 0; i < MAX_ZERO_CROSSINGS; i++) {
        pulseStartIndices[i] = 0;
        pulseStartValues[i] = 0;
        pulseEndIndices[i] = 0;
        pulseEndValues[i] = 0;
    }
    numPulseStarts = 0;
    numPulseEnds = 0;

    for (int i = 0; i < HISTORY_BUFFER_SIZE; i++) {
        filteredHistory[i] = 0;
        derivativeHistory[i] = 0;
        historyTimestamps[i] = 0;
    }

    historyWriteIndex = 0;
    historyInitialized = false;
    currentMaxSlopeVal = 0.0;
    procState = INIT_PPG;
}

void PPG::lpFilter(float input) {
    for (int i = NB - 1; i > 0; i--) {
        lp_history[i] = lp_history[i - 1];
        filteredSample[i] = filteredSample[i - 1];
    }
    lp_history[0] = input;

    float sum = 0;
    for (int i = 0; i < NB; i++) {
        sum += B[i] * lp_history[i];
    }
    filteredSample[0] = sum;
}

void PPG::detectPeak() {
    if (numSamp < 2) return;

    filtDerivative[1] = filtDerivative[0];
    float rawDeriv = filteredSample[0] - filteredSample[1];
    filtDerivative[0] = rawDeriv;

    filteredHistory[historyWriteIndex] = filteredSample[0];
    derivativeHistory[historyWriteIndex] = rawDeriv;
    historyTimestamps[historyWriteIndex] = timestamp;
    historyWriteIndex = (historyWriteIndex + 1) % HISTORY_BUFFER_SIZE;
    if (!historyInitialized && historyWriteIndex == 0) {
        historyInitialized = true;
    }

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
                heartbeat = false;
                pulse_completed = true;
                csvEvent = "PEAK_END";
            }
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
                if (candidatePulseWidth >= 1) {
                    uint32_t timeSinceLastMaxDiff = indMaxDiff - lastindMaxDiff;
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

                        uint64_t rr_timestamp = 0;
                        uint32_t rr_samples = 0;
                        if (lastPulseStartTime != 0) {
                            rr_timestamp = currentFeatures.pulse_st - lastPulseStartTime;
                            rr_samples = startIndex - lastPulseStartIndex;
                            currentFeatures.ppg_rr_int = rr_timestamp;
                        }

                        lastPulseStartTime = pulseStartTime;
                        lastPulseStartIndex = startIndex;

                        // Set flags on correct sample numbers (buffer allows delayed update)
                        if (numSamp - indMaxDiff < CSV_BUF_SIZE)
                            csvBuf[indMaxDiff % CSV_BUF_SIZE].peakFlag = 100000;
                        if (numSamp - startIndex < CSV_BUF_SIZE)
                            csvBuf[startIndex % CSV_BUF_SIZE].startFlag = 100000;

                        int32_t samplesAgoMid = numSamp - indMaxDiff;
                        currentFeatures.pulse_midt = historyTimestamps[(historyWriteIndex - samplesAgoMid - 1 + HISTORY_BUFFER_SIZE) % HISTORY_BUFFER_SIZE];
                        lastindMaxDiff = indMaxDiff;
                        heartbeat = true;
                    }
                }
                procState = SEARCH_PEAK_PPG;
            }
            break;
    }

    if (pulse_completed && numPulseStarts > 0 && numPulseEnds > 0) {
        currentFeatures.pulse_width = currentFeatures.pulse_endt - currentFeatures.pulse_st;
        currentFeatures.pulse_height = (int64_t)(pulseStartVal);
        csvEvent = "PULSE_COMPLETE";

        uint8_t index = featureWriteIndex % MAX_FEATURE_BUFFER;
        pulseWidths[index] = currentFeatures.pulse_width;
        pulseStartIndices[index] = currentFeatures.pulse_st;
        pulseStartValues[index] = currentFeatures.pulse_height;
        pulseEndIndices[index] = currentFeatures.pulse_endt;
        pulseMid[index] = currentFeatures.pulse_midt;
        rrIntervals[index] = currentFeatures.ppg_rr_int;

        featureWriteIndex = (featureWriteIndex + 1) % MAX_FEATURE_BUFFER;
        if (numFeatures < MAX_FEATURE_BUFFER) numFeatures++;
        if (numFeatures == MAX_FEATURE_BUFFER && featureWriteIndex == 0) numFeatures = 0;

        pulse_completed = false;
    }

#if PPG_CSV_LOG
    {
      //  int wavelength = atoi(label);
       // if (wavelength == 950) {
       //     Serial.printf("%d,%u,%llu,%.4f,%d,%.4f\n",
       //         wavelength, numSamp, timestamp, filteredSample[0], peakFlag, rawDeriv);
       // }
      //  peakFlag = 0;
    }
#endif
}
