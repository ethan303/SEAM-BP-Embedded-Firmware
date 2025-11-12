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
    
    ecg = new ADS1293(DRDY_PIN, CSB_PIN);
     ecg->begin(SCK_PIN, MISO_PIN, MOSI_PIN);
     ecg->applyGlobalConfig(GlobalConfig::End);
  	 ecg->configureChannel1(FlexCh1Mode::Default);
	 ecg->configureChannel2(FlexCh2Mode::Default);
	 ecg->enableCommonModeDetection(CMDetMode::Enabled);
	 ecg->configureRLD(RLDMode::Default);
	 ecg->configureOscillator(OscMode::Default);
 
	 ecg->configureAFEShutdown(AFEShutdownMode::AFE_On);
	 ecg->setSamplingRate(ADS1293::SamplingRate::SPS_200);

	 ecg->setChannelGain(1, ADS1293::PgaGain::G8);
	 ecg->setChannelGain(2, ADS1293::PgaGain::G8);
	 ecg->setChannelGain(3, ADS1293::PgaGain::G8);

	 ecg->configureDRDYSource(DRDYSource::Default);
	 ecg->configureChannelConfig(ChannelConfig::Default3Lead);
	 ecg->applyGlobalConfig(GlobalConfig::Start);
    // DEBUGGING ----------------------------------
    Serial.println("ECG module initialized.");
    // --------------------------------------------
}

void ECG::update() {
    #if DEBUG
     Serial.printf("[DEBUG] Value of num_samples: %d\n", fifo_size);
    #endif

    while(getSample(rawSample)){
        timestamp += 5; // 200Hz
        numSamp++;
        baselineUpdate();
        firFilter();
        detectRPeak();
        // Serial.printf(">ecg1:%d\n", filteredSample[0]);
        #if SENDSERIAL
            sendSerialECG(timestamp, filteredSample[0], rawSample, filtDerivative[0]);
        #endif
    }
    
}

bool ECG::getSample(int32_t& sample) {
    if(fifo_size == 0){
		return false; // No more samples to pop
	} else {
		// Some samples are left to be read
		sample = ecg_fifo[fifo_head];
		fifo_head = (fifo_head + 1) % ECG_LEN;
		fifo_size--;
		return true;
	}
}

void ECG::pushSample(int32_t sample){
	// Puts sample into fifo
	if(fifo_size != ECG_LEN){ // Full, but circular, so keep overwriting and keep size same
		fifo_size++;
	} else {
		fifo_head = (fifo_head + 1) % ECG_LEN;
	}
	ecg_fifo[fifo_tail] = sample;
	fifo_tail = (fifo_tail + 1) % ECG_LEN;
	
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
        sum += B_ECG[i] * history[i];
    }
    filteredSample[0] = sum;

    if (!capturingWindow) {
    windowBuffer[windowIndex] = filteredSample[0];
    windowIndex = (windowIndex + 1) % WINDOW_SIZE;
    }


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

                    // // DEBUGGING: PEAK FOUND -----------------------
                    // Serial.println("----[DEBUG] R-Peak detected!!!----");
                    // Serial.print(" Sample #: "); Serial.print(numSamp);
                    // Serial.print("Index of Max Diff:"); Serial.println(indMaxDiff);
                    // Serial.print("RR Interval (ms): "); Serial.println(RRinterval);
                    // Serial.println("-----------------------------");
                    // // --------------------------------------------
                    // capturePeakWindow();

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



void ECG::sendSerialECG(uint32_t timestamp, int32_t filt, int32_t raw, int32_t deriv){
  msg[0] = 0x55; // Header

  msg[1] = (uint8_t)(timestamp & 0xFF);
  msg[2] = (uint8_t)((timestamp >> 8) & 0xFF);
  msg[3] = (uint8_t)((timestamp >> 16) & 0xFF);
  msg[4] = (uint8_t)((timestamp >> 24) & 0xFF);

  msg[5] = (uint8_t)(filt & 0xFF);
  msg[6] = (uint8_t)((filt >> 8) & 0xFF);
  msg[7] = (uint8_t)((filt >> 16) & 0xFF);
  msg[8] = (uint8_t)((filt >> 24) & 0xFF);

  msg[9] = (uint8_t)(raw & 0xFF);
  msg[10] = (uint8_t)((raw >> 8) & 0xFF);
  msg[11] = (uint8_t)((raw >> 16) & 0xFF);
  msg[12] = (uint8_t)((raw >> 24) & 0xFF);

  msg[13] = (uint8_t)(deriv & 0xFF);
  msg[14] = (uint8_t)((deriv >> 8) & 0xFF);
  msg[15] = (uint8_t)((deriv >> 16) & 0xFF);
  msg[16] = (uint8_t)((deriv >> 24) & 0xFF);

  msg[SERIAL_LENGTH-1] = msg[1];
  for(int i=2; i<SERIAL_LENGTH-1; i++){
    msg[SERIAL_LENGTH-1] = (byte) (msg[SERIAL_LENGTH-1] + msg[i]);
  }

  
  Serial.write(msg, SERIAL_LENGTH);

  Serial.flush();

}
