#include "../lib/PPG.h"
#include <Arduino.h>
#include <HardwareSerial.h>
#include <Wire.h>
#include "Adafruit_MAX1704X.h"

Adafruit_MAX17048 maxlipo;
bool addr0x36 = true;



PPG::PPG() : ppgUART(1) {
    // Create MAX86174 object
    ppg_sensor = new MAX86174(5,18);

    ppgUART.setTxBufferSize(16384);
    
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

    if (!maxlipo.begin()) {
    Serial.println(F("Couldnt find Adafruit MAX17048"));
  // found max17048!
  }
  else {
    addr0x36 = true;
    Serial.print(F("Found MAX17048"));
    Serial.print(F(" with Chip ID: 0x")); 
    Serial.println(maxlipo.getChipID(), HEX);
  }


    char received = 0;
    ulong curr_time = 0;
    uint8_t bufSize = sizeof(ulong);
    uint8_t bufi = 0;

    char buf[bufSize];


    while(ppg_sensor->begin(Wire, I2C_SPEED_FAST) == false){
        Serial.println("PPG sensor not found.");
        delay(500);
    }
    ppg_sensor->setup();
    #if DEBUG == 1
    Serial.println("PPG module initialized.");
    #endif
    ppgUART.begin(460800, SERIAL_8N1, 38, 39);

   /* bool handshaked = false;
    while (!handshaked) {
        if (ppgUART.available()) {
            char c = ppgUART.read();
            if (c == 'r') {
                // Received Request! Send Acknowledge.
                ppgUART.print('a');
                handshaked = true;
                Serial.println("Handshake! Waiting for timestamp...");
            }
        }
    }

    // COMMENT OUT FOR PPG ONLY --------------------------------------
    while (ppgUART.available() <= 0) {
       // Serial.println("Waiting...");
    }

    String timeStr = ppgUART.readStringUntil('\n');

    if (timeStr.length() > 0) {
        // Convert String to unsigned long
        // sscanf or strtoul is safer than toInt for large numbers
        sample_timestamp = strtoull(timeStr.c_str(), NULL, 10);
        Serial.printf("Synced Time: %llu\n", sample_timestamp);
    } else {
        Serial.println("Error: Timestamp timed out!");
        sample_timestamp = 0;
    }
    
    Serial.printf("Received Timestamp: %llu\n", sample_timestamp);
  //-------------------------------------------------------------------  */
}

void PPG::update() {

    if (addr0x36 == true) {
    max17048();
  }

    auto numNewSamples = checkSamples();
    static uint32_t current_time = millis();
    while(!empty()){
        readSample();
        if(raw_sample.tag == MAX86174_TAG_MEAS1_PPG2){
            numSamp++;
            sample_timestamp += 4;                      // Increment timestamp by 4 ms for each new sample at 250 Hz

            hpfFilter();                                // Apply high-pass filter first (removes baseline drift)
            lpfFilter();                                // Apply low-pass filter on HPF output (removes high-frequency noise)
            
            // Store in history buffer (circular)
            filteredHistory[historyWriteIndex] = filteredSample[0];
            derivativeHistory[historyWriteIndex] = filtDerivative[0];
            historyTimestamps[historyWriteIndex] = sample_timestamp;
            historyWriteIndex = (historyWriteIndex + 1) % HISTORY_BUFFER_SIZE;
            
            // ensure history has enough values
           // if (numSamp >= numCoefficients + HISTORY_BUFFER_SIZE) {
            //    historyInitialized = true;
           // }
            filtIndex++;

            
            detectPeak();
           // sendfiltSamp();
            
            
            #if DEBUG == 1
            //sendSerial(sample_timestamp, (raw_sample.val - 250000), (int32_t)(filteredSample[0]), (testMaxDiff));
           // sendSerial(sample_timestamp, (int32_t)(filteredSample[0]));
           sendSerial(sample_timestamp, (int32_t)(filteredSample[0]), testMaxDiff, testPeak, testEnd);
           //testMaxDiff = 0;
          // testPeak = 0;
          // testEnd = 0;
           // Serial.printf(">Raw Sample: %d\n", raw_sample.val);
           // Serial.printf(">Filtered Sample: %.2f at Index:  %d\n", filteredSample[0], numSamp);
           // Serial.printf(">Derivative: %.2f at index: %d\n", filtDerivative[0], numSamp);
            #endif 
            
        }  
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

    if (!capturingWindow) {
        windowBuffer[windowIndex] = filteredSample[0];
        windowIndex = (windowIndex + 1) % WINDOW_SIZE;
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
                Serial.printf("[DEBUG] Pulse End detected at postZeroCrossIndex: %d, End Time: %llu ms\n", postZeroCrossInd, pulseEndTime);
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
        
        // Debug print for completed pulse
        #if DEBUG == 1
        Serial.printf("[DEBUG] Pulse completed - Start: %llu ms, Mid: %llu ms, End: %llu ms, Width: %llu ms, Height: %lld, RR Interval: %llu ms\n", 
                      currentFeatures.pulse_st, currentFeatures.pulse_midt, currentFeatures.pulse_endt, currentFeatures.pulse_width, currentFeatures.pulse_height, 
                    currentFeatures.ppg_rr_int);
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

void PPG::sendSerial(uint32_t timestamp, int32_t ppg_filtered, int32_t testMaxDiff, int32_t testPeak, int32_t testEnd){
  msg[0] = 0x55; // Header


  msg[1] = (uint8_t)(timestamp & 0xFF);
  msg[2] = (uint8_t)((timestamp >> 8) & 0xFF);
  msg[3] = (uint8_t)((timestamp >> 16) & 0xFF);
  msg[4] = (uint8_t)((timestamp >> 24) & 0xFF);

  msg[5] = (uint8_t)((ppg_filtered & 0xFF));
  msg[6] = (uint8_t)((ppg_filtered >> 8) & 0xFF);
  msg[7] = (uint8_t)((ppg_filtered >> 16) & 0xFF);
  msg[8] = (uint8_t)((ppg_filtered >> 24) & 0xFF);

  msg[9] = (uint8_t)((testMaxDiff & 0xFF));
  msg[10] = (uint8_t)((testMaxDiff >> 8) & 0xFF);
  msg[11] = (uint8_t)((testMaxDiff >> 16) & 0xFF);
  msg[12] = (uint8_t)((testMaxDiff >> 24) & 0xFF);

  msg[13] = (uint8_t)((testPeak & 0xFF));
  msg[14] = (uint8_t)((testPeak >> 8) & 0xFF);
  msg[15] = (uint8_t)((testPeak >> 16) & 0xFF);
  msg[16] = (uint8_t)((testPeak >> 24) & 0xFF);

  msg[17] = (uint8_t)((testEnd & 0xFF));
  msg[18] = (uint8_t)((testEnd >> 8) & 0xFF);
  msg[19] = (uint8_t)((testEnd >> 16) & 0xFF);
  msg[20] = (uint8_t)((testEnd >> 24) & 0xFF);

  msg[SERIAL_LENGTH-1] = msg[1];
  for(int i=2; i<SERIAL_LENGTH-1; i++){
    msg[SERIAL_LENGTH-1] = (byte) (msg[SERIAL_LENGTH-1] + msg[i]);
  }
  Serial.write(msg, SERIAL_LENGTH);
}

void PPG::sendFeatures() {
//ppgUART.printf("FEAT_START,%d\n", MAX_FEATURE_BUFFER);
    ppgUART.printf("F");
    #if DEBUG == 1
    Serial.println("[TX_BATCH] Sending ASCII feature batch over ppgUART.");
    #endif

    uint8_t index = featureWriteIndex % MAX_FEATURE_BUFFER;
        
        // Index, Width, Height, RR, StartTime, MidTime, EndTime
        ppgUART.printf("%llu,%llu,%llu,%llu,%llu,%llu\n",
                       pulseWidths[index],                    // Pulse Width 
                       pulseStartValues[index],               // Pulse Height 
                       rrIntervals[index],                    // RR Interval 
                       pulseStartIndices[index],              // Pulse Start Time 
                       pulseMid[index],                       // Pulse Mid Time 
                       pulseEndIndices[index]);               // Pulse End Time 

        // Small delay to allow UART buffer to clear
 //   }
    Serial.println("[TX_BATCH] Features Sent.");
  //  ppgUART.printf("FEAT_END\n");

}


void PPG::sendWindow() {
    Serial.println("[BATCH] Sending Window...");
    ppgUART.print('W'); // Header

    // Create a temporary buffer for formatting to avoid multiple printf calls
    char buffer[32]; 

    for (uint16_t i = 0; i < HISTORY_BUFFER_SIZE; i++) {
        // Format string
        int len = sprintf(buffer, "%.4f\n", filteredHistory[i]);

        // Write to UART hardware buffer
        ppgUART.write((uint8_t*)buffer, len);

        // Only delay if the hardware buffer is physically full to prevent data loss
        // This is much faster than blind delay(1)
        if (ppgUART.availableForWrite() < 32) {
            ppgUART.flush(); // Wait for buffer to clear slightly
        }
    }

    fiveSecIndex = 0;
    fullWindowReady = false;
    Serial.println("[BATCH] Window Sent.");
}

void PPG::sendfiltSamp() {

    //ppgUART.printf("W");
    ppgUART.printf("%.2f", filteredSample[0]);

    #if DEBUG == 1
    Serial.println("[TX_BATCH] ASCII transfer complete.");
    #endif
}

/*void PPG::sendWindow() {
 //   ppgUART.printf("WINDOW_START,%d\n", HISTORY_BUFFER_SIZE); 
    Serial.println("ENTERED SEND WINDOW");
    ppgUART.printf("W");
    for (uint16_t i = 0; i < HISTORY_BUFFER_SIZE; i++) {
        // Print index and the float sample value
        ppgUART.printf("%.4f\n", 
                       fiveSecWindow[i]);

        // Small delay (critical for the 5KB window data)
    }
    
  //  ppgUART.printf("WINDOW_END\n");
    ppgUART.printf("W");
    #if DEBUG == 1
    Serial.println("[TX_BATCH] ASCII transfer complete.");
    #endif
    fiveSecIndex = 0;
    fullWindowReady = false;
} */


void PPG::max17048() {

 lastBatteryPercent = currentBatteryPercent;
currentBatteryPercent = maxlipo.cellPercent();
 
 if (lastBatteryPercent - currentBatteryPercent >= 1.0 ) {
    ppgUART.printf("B");
    ppgUART.printf("%.2f", currentBatteryPercent);
 }
}