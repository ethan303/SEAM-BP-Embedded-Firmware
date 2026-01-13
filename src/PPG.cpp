#include "../lib/PPG.h"
#include <Arduino.h>
#include <Wire.h>

extern char debug_mode; // From main.cpp
extern char ppg_config; // From main.cpp -> tells what PPG configuration we are using (for testing ideal config)


PPG::PPG(){
    // Create MAX86174 object
    ppg_sensor = new MAX86174(5,18);

    for (int w = 0; w < NUM_WAVELENGTHS; w++) {
    for (int i = 0; i < 72; i++) {
        wavelengths[w].history[i] = 0;
        wavelengths[w].hpfHistory[i] = 0;
        wavelengths[w].hpfOutput[i] = 0;
        wavelengths[w].filteredSample[i] = 0;
    }
}
    
    // Init filter buffers to 0
   /* for(int i=0; i<72; i++){
        history[i] = 0;        // HPF input buffer (raw samples)
        hpfHistory[i] = 0;      // LPF input buffer (HPF output)
        hpfOutput[i] = 0;       // HPF output buffer
        filteredSample[i] = 0;  // LPF output buffer (final output)
    }
        */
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


void PPG::begin() {

    ppg_sensor->ppg_configuration = ppg_config; // Assign class object to external var from main.cpp


    while(ppg_sensor->begin(Wire, I2C_SPEED_FAST) == false){
        Serial.println("PPG sensor not found.");
        delay(500);
    }
    ppg_sensor->setup();
    #if DEBUG == 1
    Serial.println("PPG module initialized.");
    #endif

}

void PPG::update() {

    auto numNewSamples = checkSamples();
    static uint32_t current_time = millis();
    while(!empty()){
        
        readSample();
      //  hpfFilter();                                // Apply high-pass filter first (removes baseline drift)
      //  lpfFilter();                                // Apply low-pass filter on HPF output (removes high-frequency noise)

        // Store in history buffer (circular)
       // filteredHistory[historyWriteIndex] = filteredSample[0];
      //  derivativeHistory[historyWriteIndex] = filtDerivative[0];
       // historyTimestamps[historyWriteIndex] = sample_timestamp;
       // historyWriteIndex = (historyWriteIndex + 1) % HISTORY_BUFFER_SIZE;
      //  filtIndex++;

        int wl = 0;

        switch(ppg_config){
            case '0': // Using PD0 (PPG1)
                //Serial.printf("Sample tag: %d\n", raw_sample.tag);
                switch(raw_sample.tag){
                    case MAX86174_TAG_MEAS1_PPG1:
                        // Handle PPG1 sample
                        //Serial.printf("MEAS1_PPG1 SAMPLE DETECTED\n");
                        for(int i = 72 - 1; i > 0; i--){
                            wavelengths[0].history[i] = wavelengths[0].history[i-1];
                        }
                        wavelengths[0].history[0] = raw_sample.val;
                        
                        wl = 0;
                    break;

                    case MAX86174_TAG_MEAS2_PPG1:
                        // Handle PPG2 sample
                        //Serial.printf("MEAS2_PPG1 SAMPLE DETECTED\n");
                        for(int i = 72 - 1; i > 0; i--){
                            wavelengths[1].history[i] = wavelengths[1].history[i-1];
                        }
                        wavelengths[1].history[0] = raw_sample.val;
                        wl = 1;
                    break;

                    case MAX86174_TAG_MEAS3_PPG1:
                        // Handle PPG3 sample
                        //Serial.printf("MEAS3_PPG1 SAMPLE DETECTED\n");
                        for(int i = 72 - 1; i > 0; i--){
                            wavelengths[2].history[i] = wavelengths[2].history[i-1];
                        }
                        wavelengths[2].history[0] = raw_sample.val;
                        wl = 2;
                    break;

                    case MAX86174_TAG_MEAS4_PPG1:
                        // Handle PPG4 sample
                        //Serial.printf("MEAS4_PPG1 SAMPLE DETECTED\n");
                        wl = 3;
                    break;
                    default:
                    break;
                }
            break;

            case '1': // Using PD1 (PPG2)
                switch(raw_sample.tag){
                    case MAX86174_TAG_MEAS1_PPG2:
                        // Handle PPG1 sample
                        wl = 0;
                    break;

                    case MAX86174_TAG_MEAS2_PPG2:
                        // Handle PPG2 sample
                        wl = 1;
                    break;

                    case MAX86174_TAG_MEAS3_PPG2:
                        // Handle PPG3 sample
                        wl = 2;
                    break;

                    case MAX86174_TAG_MEAS4_PPG2:
                        // Handle PPG4 sample
                        wl = 3;
                    break;

                    default:
                    break;
                }
            break;

            default:
            break;
        }

        float input = (float)(raw_sample.val);
        // hpfFilter(wavelengths[wl], input);               // Apply high-pass filter first (removes baseline drift)
        // lpfFilter(wavelengths[wl]);                       // Apply low-pass filter on HPF output (removes high-frequency noise)

        
        #if DEBUG == 1
            if(debug_mode == 'p'){
                    sendSerial((int32_t)wavelengths[0].history[0],
                    (int32_t)wavelengths[1].history[0], 
                    (int32_t)wavelengths[2].history[0],
                    (int32_t)wavelengths[3].history[0]);
            }
        #endif 
    }
}


void PPG::readSample() {
    raw_sample = ppg_sensor->samples.front();
    ppg_sensor->samples.pop_front();            // Pop front after getting new sample
    
}

uint16_t PPG::checkSamples() {
    return ppg_sensor->check();
}

bool PPG::empty(){
    return ppg_sensor->samples.empty();
}


void PPG::hpfFilter(ppg_wavelength &wl, float input) {
    // Shift history buffer (raw input samples)
    for (int i = numCoefficients - 1; i > 0; i--) {
        wl.history[i] = wl.history[i - 1];
    }
    wl.history[0] = input;

    // Shift HPF output buffer
    for (int i = numCoefficients - 1; i > 0; i--) {
        wl.hpfOutput[i] = wl.hpfOutput[i - 1];
    }

    // Apply high-pass filter on raw samples
    float sum = 0;
    for (int i = 0; i < numCoefficients; i++) {
        sum += HP_B[i] * wl.history[i];
    }
    wl.hpfOutput[0] = sum;
}

void PPG::lpfFilter(ppg_wavelength &wl) {
    // Shift LPF history buffer (HPF output samples)
    for (int i = numCoefficients - 1; i > 0; i--) {
        wl.hpfHistory[i] = wl.hpfHistory[i - 1];
    }
    wl.hpfHistory[0] = wl.hpfOutput[0];  // Use latest HPF output as LPF input

    // Shift LPF output buffer
    for (int i = numCoefficients - 1; i > 0; i--) {
        wl.filteredSample[i] = wl.filteredSample[i - 1];
    }

    // Apply low-pass filter on HPF output
    float sum = 0;
    for (int i = 0; i < numCoefficients; i++) {
        sum += LP_B[i] * wl.hpfHistory[i];
    }
    wl.filteredSample[0] = sum;

   // if (!capturingWindow) {
   //     windowBuffer[windowIndex] = filteredSample[0];
   //     windowIndex = (windowIndex + 1) % WINDOW_SIZE;
   // }
}


void PPG::detectPeak() {
if (numSamp < 2) {
        // Not enough samples to compute derivative
        return;
}

    // compute derivative
    filtDerivative[1] = filtDerivative[0];
    filtDerivative[0] = filteredSample[0] - filteredSample[1];
    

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
                    if(debug_mode == 'f'){
                        Serial.printf("[DEBUG] Pulse End detected at postZeroCrossIndex: %d, End Time: %llu ms\n", postZeroCrossInd, pulseEndTime);
                    }
                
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
                if (candidatePulseWidth >= 4) {;
                    // Check if at least minimum number of samples have passed since last maxDiff or if first detected max diff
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
                            
                            // calcuate RR interval
                            uint64_t current_rr_interval = 0.0;
                            if (lastPulseStartTime != 0) {
                            current_rr_interval = currentFeatures.pulse_st - lastPulseStartTime;
                            currentFeatures.ppg_rr_int = current_rr_interval;
                            }
                            lastPulseStartTime = pulseStartTime;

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
                           // Serial.printf("[DEBUG] Pulse Start detected at preZeroCrossIndex: %d, Start Time: %llu ms\n", preZeroCrossInd, pulseStartTime);
                           // Serial.printf("[DEBUG] Pulse Mid detected at indMaxDiff: %d, Mid Time: %llu ms\n", indMaxDiff, currentPulseMidTime);
                           // Serial.printf("Current RR Interval: %llu ms\n", current_rr_interval);
                           // Serial.printf(">BPM: %.2f\n", (60000/current_rr_interval));
                           // Serial.printf("PPG Max Slope: %.2f at Index: %d\n", maxDiff, indMaxDiff);
                           // Serial.printf("PPG Max Slope Value: %.2f\n", currentMaxSlopeVal);
                            #endif
                        
                   }
                }
                procState = SEARCH_PEAK_PPG;
            }
        break;
    } 
    if (pulse_completed && numPulseStarts > 0 && numPulseEnds > 0) {
        // Calculate pulse width from start to end
        currentFeatures.pulse_width = (currentFeatures.pulse_endt - currentFeatures.pulse_st); 
        currentFeatures.pulse_height = (int64_t)(pulseStartVal);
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
        
        // Debug print for completed pulse if debug mode is feature
        #if DEBUG == 1
        
            if(debug_mode == 'f'){ // Print features only if debug mode is feature
                Serial.printf("[DEBUG] Pulse completed - Start: %llu ms, Mid: %llu ms, End: %llu ms, Width: %llu ms, Height: %lld, RR Interval: %llu ms\n", 
                                currentFeatures.pulse_st, currentFeatures.pulse_midt, currentFeatures.pulse_endt, currentFeatures.pulse_width, currentFeatures.pulse_height, 
                                currentFeatures.ppg_rr_int);
            }
        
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

void PPG::sendSerial(int32_t wl1, int32_t wl2, int32_t wl3, int32_t wl4){
  msg[0] = 0x55; // Header


  msg[1] = (uint8_t)(wl1 & 0xFF);
  msg[2] = (uint8_t)((wl1 >> 8) & 0xFF);
  msg[3] = (uint8_t)((wl1 >> 16) & 0xFF);
  msg[4] = (uint8_t)((wl1 >> 24) & 0xFF);

  msg[5] = (uint8_t)((wl2 & 0xFF));
  msg[6] = (uint8_t)((wl2 >> 8) & 0xFF);
  msg[7] = (uint8_t)((wl2 >> 16) & 0xFF);
  msg[8] = (uint8_t)((wl2 >> 24) & 0xFF);

  msg[9] = (uint8_t)((wl3 & 0xFF));
  msg[10] = (uint8_t)((wl3 >> 8) & 0xFF);
  msg[11] = (uint8_t)((wl3 >> 16) & 0xFF);
  msg[12] = (uint8_t)((wl3 >> 24) & 0xFF);

  msg[13] = (uint8_t)((wl4 & 0xFF));
  msg[14] = (uint8_t)((wl4 >> 8) & 0xFF);
  msg[15] = (uint8_t)((wl4 >> 16) & 0xFF);
  msg[16] = (uint8_t)((wl4 >> 24) & 0xFF);


  msg[SERIAL_LENGTH-1] = msg[1];
  for(int i=2; i<SERIAL_LENGTH-1; i++){
    msg[SERIAL_LENGTH-1] = (byte) (msg[SERIAL_LENGTH-1] + msg[i]);
  }
  Serial.write(msg, SERIAL_LENGTH);
}
