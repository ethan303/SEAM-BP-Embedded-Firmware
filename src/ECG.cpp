#include "../lib/ECG.h"
#include <Arduino.h>
#include <HardwareSerial.h>

#define DRDY_PIN 6
#define CSB_PIN 5
#define SCK_PIN 36
#define MOSI_PIN 35
#define MISO_PIN 37
#define TEST_LED 11

ECG::ECG() {}


void ECG::begin() {
    

    // ecg.begin(SCK_PIN, MISO_PIN, MOSI_PIN);
  	// ecg.configureChannel1(FlexCh1Mode::Default);
	// ecg.configureChannel2(FlexCh2Mode::Default);
	// ecg.enableCommonModeDetection(CMDetMode::Enabled);
	// ecg.configureRLD(RLDMode::Default);
	// ecg.configureOscillator(OscMode::Default);

	// ecg.configureAFEShutdown(AFEShutdownMode::AFE_On);
	// ecg.setSamplingRate(ADS1293::SamplingRate::SPS_100);

	// ecg.setChannelGain(1, ADS1293::PgaGain::G8);
	// ecg.setChannelGain(2, ADS1293::PgaGain::G8);
	// ecg.setChannelGain(3, ADS1293::PgaGain::G8);

	// ecg.configureDRDYSource(DRDYSource::Default);
	// ecg.configureChannelConfig(ChannelConfig::Default3Lead);
	// ecg.applyGlobalConfig(GlobalConfig::Start);
    
    // DEBUGGING ----------------------------------
    Serial.println("ECG module initialized.");
    // --------------------------------------------
}

void ECG::update() {
   // readSample();
    numSamp++;
    baselineUpdate();
    firFilter();
    detectRPeak();
}

void ECG::readSample() {
    // read sample lol
    numSamp++;

    // DEBUGGING (every 50 samples) --------------
    if (numSamp % 50 == 0) {
        Serial.print("[DEBUG] Sample #: ");
        Serial.println(numSamp);
    }
    //  ------------------------------------------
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

                    // DEBUGGING: PEAK FOUND -----------------------
                    Serial.println("----[DEBUG] R-Peak detected!!!----");
                    Serial.print(" Sample #: "); Serial.print(numSamp);
                    Serial.print("Index of Max Diff:"); Serial.println(indMaxDiff);
                    Serial.print("RR Interval (ms): "); Serial.println(RRinterval);
                    Serial.println("-----------------------------");
                    // --------------------------------------------
                    capturePeakWindow();

                }
                procState = SEARCH_PEAK_ECG;
            }
        break;
    }      
}

void ECG::capturePeakWindow() {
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


bool ECG::getPeakWindow(float* buffer) {
    if(!windowSend) return false;
    for(uint16_t i=0; i<WINDOW_SIZE; i++){
        buffer[i] = peakWindow[i];
    }
    windowSend = false; // clear after reading
    return true;
}



// Getters
//int32_t ECG::getRawSample() { return rawSample; }
float ECG::getFilteredSample() { return filteredSample[0]; }
uint16_t ECG::getRRInterval() { return RRinterval; }
bool ECG::RpeakDetected() { return heartbeat; }
