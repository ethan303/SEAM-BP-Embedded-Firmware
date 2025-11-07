#include "../lib/PPG.h"
#include <Arduino.h>
#include <HardwareSerial.h>


PPG::PPG() {
    // Create MAX86174 object
    ppg_sensor = new MAX86174(5,18);

    // Init filter buffers to 0
    for(int i=0; i<72; i++){
        history[i] = 0;
        filteredSample[i] = 0;
    }
    for(int i=0; i<3; i++){
        filtDerivative[i] = 0;
    }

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
    //Serial.printf("Value of numNewSamples: %d\n", numNewSamples);
    static uint32_t current_time = millis();
    while(!empty()){
        
        readSample();
        baselineUpdate();
        if(raw_sample.tag == MAX86174_TAG_MEAS1_PPG2){
            sample_timestamp += 5;
            firFilter();
            peak = 0;
            detectPeak();
            #if DEBUG == 1
            // Serial.printf("Current time between serial sends: %d\n", (millis() - current_time)); // Measures time between sending (for assessing precise BW usage)
            // current_time = millis();
            // Serial.printf("Sending serial peak value of: %d\n", peak);
            //sendSerial(sample_timestamp, raw_sample.val, filteredSample[0], peak);
             Serial.printf(">Timestamp: %d\n", sample_timestamp);
            // Serial.printf(">Raw sample: %d\n", raw_sample.val);
             Serial.printf(">Filtered Sample: %.2f\n", filteredSample[0]);

            #endif
        }
        
    }
    
}

void PPG::readSample() {
    // read sample lol
    numSamp++;

    raw_sample = ppg_sensor->samples.front();
    ppg_sensor->samples.pop_front(); // Pop front after getting new sample
}

uint16_t PPG::checkSamples() {
    return ppg_sensor->check();
}

bool PPG::empty(){
    return ppg_sensor->samples.empty();
}


void PPG::baselineUpdate() {
    // OLD BASELINE ALG
    sumBaseline += float(raw_sample.val);
    baselineCount++;
    if (baselineCount >= baselineWindow) {
        baseline = sumBaseline / baselineWindow;
        sumBaseline = 0;
        baselineCount = 0;
        //Serial.printf("New baseline: %d\n", baseline);
    }

    // static bl_array[BL_WIN]
    
    // // NEW BASELINE ALG??
    // static int bl_first_fill = 1;
    // bl_sum -= bl_array[baseline_count]; // Subtract oldest element out
    // bl_array[baseline_count] = current_samp; // Insert new into oldest that we just subtracted
    // bl_sum += bl_array[baseline_count];
    // baseline_count++;
    // baseline_count = baseline_count % BL_WIN;
    // baseline = (bl_first_fill < 128) ? (bl_sum/bl_first_fill) : (bl_sum/BL_WIN);
    // bl_first_fill++;
}


void PPG::firFilter() {
    // shift history buffer
    for (int i = numCoefficients - 1; i > 0; i--) {
        history[i] = history[i - 1];
    }
    
    history[0] = (float)raw_sample.val;


    // shift filtered output
    for (int i = numCoefficients - 1; i > 0; i--) {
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
    //Serial.printf(">Derivative:%.2f\n", filtDerivative[0]);
    heartbeat = false;
    windowSend = false; 

    switch(procState) {
        case INIT_PPG:
            if (filtDerivative[0] < PPG_DER_THRESHOLD) {
                procState = SEARCH_PEAK_PPG;
                currentMaxDiff = filtDerivative[0];
                indMaxDiff = numSamp;
                //Serial.printf("Init_PPG: Found first instance\n");
            }
        break;

        case SEARCH_PEAK_PPG:
            if (filtDerivative[0] <= PPG_DER_THRESHOLD && filtDerivative[1] > PPG_DER_THRESHOLD) {
                indMaxDiff = numSamp;
                currentMaxDiff = filtDerivative[0];
                candidatePulseWidth = 1;
                procState = PEAK_CANDIDATE_PPG;
                //Serial.printf("Search_peak_PPG: Found candidate!\n");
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
                if (candidatePulseWidth >= 2) { // Changed to 1, in our case looks like it might not be >=2?
                    peak = currentMaxDiff;
                    RRinterval = (indMaxDiff - lastindMaxDiff) * fsInterval;
                    lastindMaxDiff = indMaxDiff;
                    heartbeat = true;
                    // // DEBUGGING: PEAK FOUND -----------------------
                    // Serial.println("----[DEBUG] R-Peak detected!!!----");
                    // Serial.print(" Sample #: "); Serial.print(numSamp);
                    // Serial.print("Index of Max Diff:"); Serial.println(indMaxDiff);
                    // Serial.print("RR Interval (PPG) (ms): "); Serial.println(RRinterval);
                    // Serial.println("-----------------------------");
                    // // --------------------------------------------
                    //capturePeakWindow();
                    
                    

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

void PPG::sendSerial(uint32_t timestamp, int32_t ppg1, int32_t ppg2, int32_t peak){
  msg[0] = 0x55; // Header


  msg[1] = (uint8_t)(timestamp & 0xFF);
  msg[2] = (uint8_t)((timestamp >> 8) & 0xFF);
  msg[3] = (uint8_t)((timestamp >> 16) & 0xFF);
  msg[4] = (uint8_t)((timestamp >> 24) & 0xFF);

  msg[5] = (uint8_t)((ppg1 & 0xFF));
  msg[6] = (uint8_t)((ppg1 >> 8) & 0xFF);
  msg[7] = (uint8_t)((ppg1 >> 16) & 0xFF);
  msg[8] = (uint8_t)((ppg1 >> 24) & 0xFF);

  msg[9] = (uint8_t)((ppg2 & 0xFF));
  msg[10] = (uint8_t)((ppg2 >> 8) & 0xFF);
  msg[11] = (uint8_t)((ppg2 >> 16) & 0xFF);
  msg[12] = (uint8_t)((ppg2 >> 24) & 0xFF);

  msg[13] = (uint8_t)((peak & 0xFF));
  msg[14] = (uint8_t)((peak >> 8) & 0xFF);
  msg[15] = (uint8_t)((peak >> 16) & 0xFF);
  msg[16] = (uint8_t)((peak >> 24) & 0xFF);

  msg[SERIAL_LENGTH-1] = msg[1];
  for(int i=2; i<SERIAL_LENGTH-1; i++){
    msg[SERIAL_LENGTH-1] = (byte) (msg[SERIAL_LENGTH-1] + msg[i]);
  }
  Serial.write(msg, SERIAL_LENGTH);
  peak = 0;
}



// Getters
//int32_t ECG::getRawSample() { return rawSample; }
float PPG::getFilteredSample() { return filteredSample[0]; }
uint16_t PPG::getInterval() { return RRinterval; }
bool PPG::peakDetected() { return heartbeat; }
