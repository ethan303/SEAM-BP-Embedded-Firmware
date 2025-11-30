#include "../lib/PPG.h"
#include <Arduino.h>
#include <HardwareSerial.h>


PPG::PPG() {
    // Create MAX86174 object
    ppg_sensor = new MAX86174(5,18);

    // Init filter buffers to 0
    for(int i=0; i<72; i++){
        history[i] = 0;        // HPF input buffer (raw samples)
        hpfHistory[i] = 0;      // LPF input buffer (HPF output)
        hpfOutput[i] = 0;       // HPF output buffer
        filteredSample[i] = 0;  // LPF output buffer (final output)
    }
    for(int i=0; i<3; i++){
        filtDerivative[i] = 0;
    }
    
    // Initialize zero crossing buffer
    for(int i=0; i<MAX_PEAKS_BUFFER; i++){
        peakIndices[i] = 0;
        peakValues[i] = 0;
    }
    numPeaks = 0;
    // Initialize history buffers
    for(int i=0; i<HISTORY_BUFFER_SIZE; i++){
        filteredHistory[i] = 0;
        derivativeHistory[i] = 0;
        historyTimestamps[i] = 0;
    }
    historyWriteIndex = 0;
    historyInitialized = false;
    
    // Initialize features
    currentFeatures.valid = false;
    dicroticNotchDetected = false;
    prevPeakIndex = 0;
    prevPeakTime = 0;
    prevBaseline = 0.0;
    
}


void PPG::begin() {

    while(ppg_sensor->begin(Wire, I2C_SPEED_FAST) == false){
        Serial.println("PPG sensor not found.");
        delay(500);
    }
    ppg_sensor->setup();
    // DEBUGGING ----------------------------------
    Serial.println("PPG module initialized.");
    // --------------------------------------------
}

void PPG::update() {
    auto numNewSamples = checkSamples();
    static uint32_t current_time = millis();
    while(!empty()){
        readSample();
        if(raw_sample.tag == MAX86174_TAG_MEAS1_PPG2){
            hpfFilter();           // Apply high-pass filter first (removes baseline drift)
            lpfFilter();           // Apply low-pass filter on HPF output (removes high-frequency noise)
            
            // Store in history buffer (circular)
            filteredHistory[historyWriteIndex] = filteredSample[0];
            derivativeHistory[historyWriteIndex] = filtDerivative[0];
            historyTimestamps[historyWriteIndex] = sample_timestamp;
            historyWriteIndex = (historyWriteIndex + 1) % HISTORY_BUFFER_SIZE;
            if (numSamp >= numCoefficients + HISTORY_BUFFER_SIZE) {
                historyInitialized = true;
            }
            
            maxDiff = 0;
            dicroticNotchDetected = false;
            currentFeatures.valid = false;
            detectPeak();
            // detectDicroticNotch() is now called only when a new zero crossing is detected
            #if DEBUG == 1
            // Serial.printf("Current time between serial sends: %d\n", (millis() - current_time)); // Measures time between sending (for assessing precise BW usage)
            // current_time = millis();
            // Serial.printf("Sending serial peak value of: %d\n", peak);
            //sendSerial(sample_timestamp, raw_sample.val, filteredSample[0], peak);
           // Serial.printf(">Timestamp: %d\n", sample_timestamp);
            //Serial.printf(">Raw sample: %d\n", raw_sample.val);
           // Serial.printf(">Filtered Sample: %.2f\n", filteredSample[0]);
            #endif
        }
        
    }
    
}

void PPG::readSample() {
    numSamp++;
    raw_sample = ppg_sensor->samples.front();
    ppg_sensor->samples.pop_front(); // Pop front after getting new sample
    sample_timestamp += 4; // Increment timestamp by 4 ms for each new sample at 250 Hz
}

uint16_t PPG::checkSamples() {
    return ppg_sensor->check();
}

bool PPG::empty(){
    return ppg_sensor->samples.empty();
}


void PPG::hpfFilter() {
    // Shift history buffer (raw input samples)
    for (int i = numCoefficients - 1; i > 0; i--) {
        history[i] = history[i - 1];
    }
    history[0] = (float)raw_sample.val;

    // Shift HPF output buffer
    for (int i = numCoefficients - 1; i > 0; i--) {
        hpfOutput[i] = hpfOutput[i - 1];
    }

    // Apply high-pass filter on raw samples
    float sum = 0;
    for (int i = 0; i < numCoefficients; i++) {
        sum += HP_B[i] * history[i];
    }
    hpfOutput[0] = sum;
}

void PPG::lpfFilter() {
    // Shift LPF history buffer (HPF output samples)
    for (int i = numCoefficients - 1; i > 0; i--) {
        hpfHistory[i] = hpfHistory[i - 1];
    }
    hpfHistory[0] = hpfOutput[0];  // Use latest HPF output as LPF input

    // Shift LPF output buffer
    for (int i = numCoefficients - 1; i > 0; i--) {
        filteredSample[i] = filteredSample[i - 1];
    }

    // Apply low-pass filter on HPF output
    float sum = 0;
    for (int i = 0; i < numCoefficients; i++) {
        sum += LP_B[i] * hpfHistory[i];
    }
    filteredSample[0] = sum;
}


void PPG::detectPeak() {

    filtDerivative[1] = filtDerivative[0];
    filtDerivative[0] = filteredSample[0] - filteredSample[1];

    RRinterval = 0;

    heartbeat = false;
    windowSend = false; 

    switch(procState) {
        case INIT_PPG: {
            if (filtDerivative[0] < PPG_DER_THRESHOLD) {
                procState = SEARCH_PPG;
                currentMaxDiff = filtDerivative[0];
                indMaxDiff = numSamp;
            }
            if (filtDerivative[0] < 0 && filtDerivative[1] >= MIN_PREV_DERIVATIVE_VALUE) {
                currentPeakIndex = numSamp;
                currentPeakValue = filteredSample[0];
                procState = SEARCH_PPG;
            }
        }
        break;

        case SEARCH_PPG: {
            if (filtDerivative[0] <= PPG_DER_THRESHOLD && filtDerivative[1] > PPG_DER_THRESHOLD) {
                indMaxDiff = numSamp;
                currentMaxDiff = filtDerivative[0];
                candidatePulseWidth = 1;
                procState = MAXSLOPE_CANDIDATE_PPG;
            }

            float derivDiff = fabsf(filtDerivative[1] - filtDerivative[0]);

            if (derivDiff >= MIN_DERIVATIVE_DIFF) {
                procState = PEAK_CANDIDATE_PPG;
            }
        }
        break;

        case PEAK_CANDIDATE_PPG: {
            uint32_t timeSinceLastPeak = currentPeakIndex - lastPeakIndex;

            if (timeSinceLastPeak >= MIN_PEAK_INTERVAL_SAMPLES || lastPeakIndex == 0) {
                if (lastPeakIndex > 0 && numPeaks > 0) {
                    // rr interval = current sample num - last zero crossing sample num * fsInterval
                    RRinterval = (currentPeakIndex - lastPeakIndex) * fsInterval;
                } else {
                    // First peak
                    RRinterval = 0;
                }
                bool validRRInterval = (lastPeakIndex == 0) || (RRinterval >= MIN_RR_INTERVAL_MS && RRinterval <= MAX_RR_INTERVAL_MS);
                if (validRRInterval) {
                    // Store in circular buffer
                    peakIndices[numPeaks % MAX_PEAKS_BUFFER] = currentPeakIndex;
                    peakValues[numPeaks % MAX_PEAKS_BUFFER] = currentPeakValue;
                    if (numPeaks < MAX_PEAKS_BUFFER) {
                        numPeaks++;
                    }

                    peak = currentPeakValue;
                    lastPeakIndex = currentPeakIndex;  // Update last zero crossing
                    heartbeat = true;
                    #if DEBUG == 1
                    Serial.println("========== [DEBUG] PEAK DETECTED ==========");
                    Serial.print("  Sample #: "); Serial.println(numSamp);
                    Serial.print("  Peak Index: "); Serial.println(currentPeakIndex);
                    Serial.print("  Timestamp: "); Serial.print(sample_timestamp / 1000.0); Serial.println(" s");
                    Serial.print("  Current Peak Value: "); Serial.println(currentPeakValue, 4);
                    Serial.println("----------------------------------------");
                    #endif
                }
            }
            procState = SEARCH_PPG;
        }
        break;
        
        case MAXSLOPE_CANDIDATE_PPG: {
            if (filtDerivative[0] < PPG_DER_THRESHOLD) {
                candidatePulseWidth++;
                if (filtDerivative[0] <= currentMaxDiff) {
                    currentMaxDiff = filtDerivative[0];
                    indMaxDiff = numSamp;
                }
            } else {
                if (candidatePulseWidth >= 1) {
                    // Check if at least minimum number of samples have passed since last maxDiff or if first detected max diff
                    uint32_t timeSinceLastMaxDiff = indMaxDiff - lastindMaxDiff;
                    if (timeSinceLastMaxDiff >= MIN_PEAK_INTERVAL_SAMPLES || lastindMaxDiff == 0) {
                        if (currentMaxDiff < 0) {
                            maxDiff = currentMaxDiff;
                            lastindMaxDiff = indMaxDiff;
                            // Circular buffer: overwrite old entries when full
                            slopeIndices[numSlopes % MAX_SLOPE_BUFFER] = indMaxDiff;
                            slopeValues[numSlopes % MAX_SLOPE_BUFFER] = maxDiff;
                            if (numSlopes < MAX_SLOPE_BUFFER) {
                                numSlopes++;
                            }
                            #if DEBUG == 1
                             Serial.println("========== [DEBUG] MAX SLOPE DETECTED ==========");
                             Serial.print("  Sample #: "); Serial.println(numSamp);
                             Serial.print("  Max Slope Index: "); Serial.println(indMaxDiff);
                             Serial.print("  Timestamp: "); Serial.print(sample_timestamp / 1000.0); Serial.println(" s");
                             Serial.print("  Max Derivative Value: "); Serial.println(currentMaxDiff, 4);
                             Serial.println("----------------------------------------");
                            #endif
                        }
                    }
                }
                procState = SEARCH_PPG;
            }
        }
        break;
    }      
}

void PPG::detectDicroticNotch() {
    /*
    // Detect dicrotic notch when a zero crossing is detected
    // Search backwards in history buffer for local minimum in derivative
    if (numZeroCrossings == 0 || !historyInitialized) {
        dicroticNotchDetected = false;
        return;
    }
    
    // Get the most recent zero crossing
    uint8_t lastZCIndex = (zeroCrossingWriteIndex - 1 + MAX_ZERO_CROSSINGS) % MAX_ZERO_CROSSINGS;
    uint32_t zeroCrossingIndex = zeroCrossingIndices[lastZCIndex];
    
    // Only process if this is a new zero crossing (not already processed)
    if (zeroCrossingIndex == lastProcessedZeroCrossing) {
        dicroticNotchDetected = false;
        return;  // Already processed this zero crossing
    }
    
    // Mark this zero crossing as processed
    lastProcessedZeroCrossing = zeroCrossingIndex;
    
    // Need enough history to search backwards
    if (zeroCrossingIndex < DICROTIC_NOTCH_SEARCH_BEFORE + DICROTIC_NOTCH_SEARCH_WINDOW) {
        dicroticNotchDetected = false;
        return;
    }
    
    // Search window: from (zeroCrossingIndex - BEFORE - WINDOW) to (zeroCrossingIndex - BEFORE)
    uint32_t searchStart = zeroCrossingIndex - DICROTIC_NOTCH_SEARCH_BEFORE - DICROTIC_NOTCH_SEARCH_WINDOW;
    uint32_t searchEnd = zeroCrossingIndex - DICROTIC_NOTCH_SEARCH_BEFORE;
    
    // Find local minimum in derivative within search window
    float minDerivative = 0;
    uint32_t minIndex = 0;
    bool foundLocalMin = false;
    
    // Search in history buffer (map indices to circular buffer)
    for (uint32_t i = searchStart + 1; i < searchEnd - 1 && i < numSamp; i++) {
        // Calculate position in circular buffer
        int32_t samplesAgo = numSamp - i;
        if (samplesAgo < 0 || samplesAgo >= HISTORY_BUFFER_SIZE) continue;
        
        int histIdx = (historyWriteIndex - samplesAgo - 1 + HISTORY_BUFFER_SIZE) % HISTORY_BUFFER_SIZE;
        int prevIdx = (historyWriteIndex - (numSamp - (i-1)) - 1 + HISTORY_BUFFER_SIZE) % HISTORY_BUFFER_SIZE;
        int nextIdx = (historyWriteIndex - (numSamp - (i+1)) - 1 + HISTORY_BUFFER_SIZE) % HISTORY_BUFFER_SIZE;
        
        if (histIdx < 0 || histIdx >= HISTORY_BUFFER_SIZE) continue;
        if (prevIdx < 0 || prevIdx >= HISTORY_BUFFER_SIZE) continue;
        if (nextIdx < 0 || nextIdx >= HISTORY_BUFFER_SIZE) continue;
        
        // Check if this is a local minimum
        if (derivativeHistory[histIdx] < derivativeHistory[prevIdx] && 
            derivativeHistory[histIdx] < derivativeHistory[nextIdx]) {
            if (!foundLocalMin || derivativeHistory[histIdx] < minDerivative) {
                minDerivative = derivativeHistory[histIdx];
                minIndex = i;
                foundLocalMin = true;
            }
        }
    }
    
    if (foundLocalMin) {
        int32_t samplesAgo = numSamp - minIndex;
        int histIdx = (historyWriteIndex - samplesAgo - 1 + HISTORY_BUFFER_SIZE) % HISTORY_BUFFER_SIZE;
        if (histIdx >= 0 && histIdx < HISTORY_BUFFER_SIZE) {
            dicroticNotchValue = filteredHistory[histIdx];
            dicroticNotchTime = historyTimestamps[histIdx];
            dicroticNotchDetected = true;
            
            #if DEBUG == 1
            Serial.println("----[DEBUG] Dicrotic Notch Detected----");
            Serial.print("  Sample #: "); Serial.println(minIndex);
            Serial.print("  Timestamp: "); Serial.print(dicroticNotchTime); Serial.println(" ms");
            Serial.print("  Value: "); Serial.println(dicroticNotchValue, 4);
            Serial.print("  Samples before zero crossing: "); Serial.println(zeroCrossingIndex - minIndex);
            Serial.println("----------------------------------------"); 
            #endif
        } else {
            dicroticNotchDetected = false;
        }
    } else {
        dicroticNotchDetected = false;
    }
    */
}

void PPG::extractPPGFeatures() {
    // Extract all PPG features when a peak is detected
    /*currentFeatures.valid = false;
    
    // 1. Time of peak
    currentFeatures.timeOfPeak_ms = (float)sample_timestamp;
    
    // 2. Time of max derivative (same as peak location)
    currentFeatures.timeOfMaxDerivative_ms = (float)sample_timestamp;
    currentFeatures.maxSlopeValue = currentMaxDiff;
    
    // 3. Find left and right zero crossings for pulse width
    uint32_t leftZeroCrossing = 0;
    uint32_t rightZeroCrossing = 0;
    uint32_t leftZCTime = 0;
    uint32_t rightZCTime = 0;
    
    // Search zero crossing buffer (circular) - search full buffer size
    uint8_t searchCount = (numZeroCrossings < MAX_ZERO_CROSSINGS) ? numZeroCrossings : MAX_ZERO_CROSSINGS;
    for (uint8_t i = 0; i < searchCount; i++) {
        uint8_t idx = (zeroCrossingWriteIndex - searchCount + i + MAX_ZERO_CROSSINGS) % MAX_ZERO_CROSSINGS;
        if (zeroCrossingIndices[idx] < indMaxDiff && zeroCrossingIndices[idx] > leftZeroCrossing) {
            leftZeroCrossing = zeroCrossingIndices[idx];
            leftZCTime = zeroCrossingTimestamps[idx];
        }
        if (zeroCrossingIndices[idx] > indMaxDiff && (rightZeroCrossing == 0 || zeroCrossingIndices[idx] < rightZeroCrossing)) {
            rightZeroCrossing = zeroCrossingIndices[idx];
            rightZCTime = zeroCrossingTimestamps[idx];
        }
    }
    
    // Calculate pulse width
    if (leftZeroCrossing > 0 && rightZeroCrossing > 0) {
        currentFeatures.pulseWidth_ms = (float)(rightZCTime - leftZCTime);
    } else {
        currentFeatures.pulseWidth_ms = 0;
    }
    
    // 4. Calculate pulse height (amplitude at left zero crossing - baseline)
    float baseline = prevBaseline;
    float leftZCValue = 0;
    
    if (leftZeroCrossing > 0 && historyInitialized) {
        // Get filtered value at left zero crossing from history
        int32_t samplesAgo = numSamp - leftZeroCrossing;
        if (samplesAgo >= 0 && samplesAgo < HISTORY_BUFFER_SIZE) {
            int histIdx = (historyWriteIndex - samplesAgo - 1 + HISTORY_BUFFER_SIZE) % HISTORY_BUFFER_SIZE;
            if (histIdx >= 0 && histIdx < HISTORY_BUFFER_SIZE) {
                leftZCValue = filteredHistory[histIdx];
            }
        }
        
        // Find minimum in history between previous peak and left zero crossing for baseline
        if (prevPeakIndex > 0 && leftZeroCrossing > prevPeakIndex) {
            float minVal = filteredHistory[(historyWriteIndex - 1 + HISTORY_BUFFER_SIZE) % HISTORY_BUFFER_SIZE];
            for (uint32_t k = prevPeakIndex; k < leftZeroCrossing && k < numSamp; k++) {
                int32_t samplesAgo = numSamp - k;
                if (samplesAgo >= 0 && samplesAgo < HISTORY_BUFFER_SIZE) {
                    int histIdx = (historyWriteIndex - samplesAgo - 1 + HISTORY_BUFFER_SIZE) % HISTORY_BUFFER_SIZE;
                    if (histIdx >= 0 && histIdx < HISTORY_BUFFER_SIZE && filteredHistory[histIdx] < minVal) {
                        minVal = filteredHistory[histIdx];
                    }
                }
            }
            baseline = minVal;
            prevBaseline = baseline;
        } else {
            // Fallback: use minimum in recent history (search full circular buffer)
            float minVal = filteredHistory[(historyWriteIndex - 1 + HISTORY_BUFFER_SIZE) % HISTORY_BUFFER_SIZE];
            for (int i = 0; i < HISTORY_BUFFER_SIZE; i++) {
                int histIdx = (historyWriteIndex - 1 - i + HISTORY_BUFFER_SIZE) % HISTORY_BUFFER_SIZE;
                if (filteredHistory[histIdx] < minVal) {
                    minVal = filteredHistory[histIdx];
                }
            }
            baseline = minVal;
            prevBaseline = baseline;
        }
    }
    
    currentFeatures.pulseHeight = leftZCValue - baseline;
    
    // 5. Dicrotic notch (already detected in detectDicroticNotch)
    if (dicroticNotchDetected) {
        currentFeatures.dicroticNotchTime_ms = (float)dicroticNotchTime;
        currentFeatures.dicroticNotchValue = dicroticNotchValue;
    } else {
        currentFeatures.dicroticNotchTime_ms = 0;
        currentFeatures.dicroticNotchValue = 0;
    }
    
    currentFeatures.valid = (currentFeatures.pulseWidth_ms > 0 && currentFeatures.pulseHeight > 0);
    
    // Update previous peak info
    prevPeakIndex = indMaxDiff;
    prevPeakTime = sample_timestamp;
    
    #if DEBUG == 1
    Serial.println("==========[DEBUG] EXTRACTED PPG FEATURES==========");
    Serial.print("  Time of Peak: "); Serial.print(currentFeatures.timeOfPeak_ms, 2); Serial.println(" ms");
    Serial.print("  Time of Max Derivative: "); Serial.print(currentFeatures.timeOfMaxDerivative_ms, 2); Serial.println(" ms");
    Serial.print("  Max Slope Value: "); Serial.println(currentFeatures.maxSlopeValue, 4);
    Serial.print("  Pulse Width: "); Serial.print(currentFeatures.pulseWidth_ms, 2); Serial.println(" ms");
    Serial.print("  Pulse Height: "); Serial.println(currentFeatures.pulseHeight, 4);
    if (dicroticNotchDetected) {
        Serial.print("  Dicrotic Notch Time: "); Serial.print(currentFeatures.dicroticNotchTime_ms, 2); Serial.println(" ms");
        Serial.print("  Dicrotic Notch Value: "); Serial.println(currentFeatures.dicroticNotchValue, 4);
    } else {
        Serial.println("  Dicrotic Notch: Not detected");
    }
    Serial.print("  Features Valid: "); Serial.println(currentFeatures.valid ? "YES" : "NO");
    Serial.print("  Left Zero Crossing: "); Serial.print(leftZeroCrossing > 0 ? "Found" : "Not found");
    if (leftZeroCrossing > 0) {
        Serial.print(" (sample "); Serial.print(leftZeroCrossing); Serial.print(", time "); Serial.print(leftZCTime); Serial.print(" ms)");
    }
    Serial.println();
    Serial.print("  Right Zero Crossing: "); Serial.print(rightZeroCrossing > 0 ? "Found" : "Not found");
    if (rightZeroCrossing > 0) {
        Serial.print(" (sample "); Serial.print(rightZeroCrossing); Serial.print(", time "); Serial.print(rightZCTime); Serial.print(" ms)");
    }
    Serial.println();
    Serial.print("  Baseline: "); Serial.println(baseline, 4);
    Serial.println("==================================================");
    #endif */
} 

struct PPG_Features PPG::getFeatures() {
    return currentFeatures;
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

void PPG::sendSerial(uint32_t timestamp, int32_t ppg1){
  msg[0] = 0x55; // Header


  msg[1] = (uint8_t)(timestamp & 0xFF);
  msg[2] = (uint8_t)((timestamp >> 8) & 0xFF);
  msg[3] = (uint8_t)((timestamp >> 16) & 0xFF);
  msg[4] = (uint8_t)((timestamp >> 24) & 0xFF);

  msg[5] = (uint8_t)((ppg1 & 0xFF));
  msg[6] = (uint8_t)((ppg1 >> 8) & 0xFF);
  msg[7] = (uint8_t)((ppg1 >> 16) & 0xFF);
  msg[8] = (uint8_t)((ppg1 >> 24) & 0xFF);

  msg[SERIAL_LENGTH-1] = msg[1];
  for(int i=2; i<SERIAL_LENGTH-1; i++){
    msg[SERIAL_LENGTH-1] = (byte) (msg[SERIAL_LENGTH-1] + msg[i]);
  }
  Serial.write(msg, SERIAL_LENGTH);
  maxDiff = 0;
}



// Getters
//int32_t ECG::getRawSample() { return rawSample; }
float PPG::getFilteredSample() { return filteredSample[0]; }
uint16_t PPG::getInterval() { return RRinterval; }
bool PPG::peakDetected() { return heartbeat; }
