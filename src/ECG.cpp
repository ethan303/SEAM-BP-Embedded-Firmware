#include "../lib/ECG.h"
#include <Arduino.h>
#include <HardwareSerial.h>
#include <math.h>
#define DRDY_PIN 6
#define CSB_PIN 5
#define SCK_PIN 36
#define MOSI_PIN 35
#define MISO_PIN 37
#define TEST_LED 11
#define SENDSERIAL 1
#define DEBUG 0

ECG::ECG() {
    // Initialize Pan-Tompkins buffers
    for(int i = 0; i < BPF_SIZE; i++) { // Should be same size
        ecg_bpf_buf[i] = 0;
        ecg_sq_buf[i] = 0;
    }
    for(int i = 0; i < DERIVATIVE_HISTORY; i++) {
        deriv_buf[i] = 0;
    }
    for(int i = 0; i < MWI_WINDOW_SIZE; i++) {
        mwi_buf[i] = 0;
    }
    for(int i = 0; i < 8; i++) {
        rr_intervals_recent[i] = 0;
        rr_intervals_nom[i] = 0;
    }
}


void ECG::begin() {
    
    ecg = new ADS1293(DRDY_PIN, CSB_PIN);
    ecg->begin(SCK_PIN, MISO_PIN, MOSI_PIN);
    
    ecg->applyGlobalConfig(GlobalConfig::End);
    ecg->configureChannel1(FlexCh1Mode::Default);
    ecg->configureChannel2(FlexCh2Mode::Default);
    ecg->enableCommonModeDetection(CMDetMode::Enabled);
    
    ecg->configureOscillator(OscMode::Default);

    ecg->configureAFEShutdown(AFEShutdownMode::AFE_On);

    ecg->setChannelGain(1, ADS1293::PgaGain::G8);
    ecg->setChannelGain(2, ADS1293::PgaGain::G8);
    ecg->setChannelGain(3, ADS1293::PgaGain::G8);

    ecg->configureDRDYSource(DRDYSource::Default);
    ecg->configureChannelConfig(ChannelConfig::Default3Lead);

    ecg->writeRegister(Register::RLD_CN, 0x01);
    // ecg->configureRLD(RLDMode::Default);

    // Output Data Rate configuration (320Hz target)
    // ODR = fs/(R1*R2*R3) R1 = 4, R2 = 5, R3 = 16
    // SDM fs should be default (102400Hz)
    ecg->writeRegister(Register::R1_RATE, 0x00); // R1 = 4 (Default)
    ecg->writeRegister(Register::R2_RATE, 0x02); // R2 = 5
    ecg->writeRegister(Register::R3_RATE_CH1, 0x10); // R3 = 16



    // Locks write access after calling start conversions, so configure sampling frequency BEFORE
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
        timestamp += 0.625; // 1600Hz ts
        nsamp++;
        rawSample -= 4100000;
        baselineUpdate();
        firFilter();
        detectRPeak();
        
        #if SENDSERIAL

            // Send filtered signal, raw signal, and integrated signal for debugging
            //sendSerialECG(nsamp, ecg_bpf_buf[0], rawSample, curr_integrated/10000, marked);
            marked = 0;
        #endif
        //Serial.printf(">ecg: %d\n", ecg_bpf_buf[0]);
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
        ECG_Features.bl_amplitude = baseline;
        sumBaseline = 0;
        baselineCount = 0;
    }
}

void ECG::firFilter() {
    // shift raw history buffer
    // numCoefficients_BPF == numCoefficients_LPF
    for (int i = numCoefficients_BPF-1; i > 0; i--) {
        raw_buf[i] = raw_buf[i - 1];
    }
    raw_buf[0] = rawSample - baseline;

    // shift BPF output
    for (int i = BPF_SIZE-1; i > 0; i--) {
        ecg_bpf_buf[i] = ecg_bpf_buf[i - 1];
    }

    // Bandpass Filter 5-15 Hz @ 267 Hz
    float sum = 0;
    for (int i = 0; i < numCoefficients_BPF; i++) {
        sum += BPF_ECG[i] * raw_buf[i];
    }
    ecg_bpf_buf[0] = sum;

    // Derivative filter call (2)
    curr_deriv = panTompkinsDerivative();
    
    // Square derivative (3)
    for (int i = SQUARED_SIZE-1; i > 0; i--) {
        ecg_sq_buf[i] = ecg_sq_buf[i - 1];
    }
    float squared = curr_deriv * curr_deriv;
    ecg_sq_buf[0] = squared;

    // Moving Window Integration (4)
    mwi_sum -= mwi_buf[mwi_index];
    mwi_buf[mwi_index] = squared;
    mwi_sum += squared;
    mwi_index = (mwi_index + 1) % MWI_WINDOW_SIZE;
    curr_integrated =  mwi_sum / MWI_WINDOW_SIZE;

    // Store in windowed buffer for feature extraction (~ 1s)
    windowBuffer[windowIndex] = ecg_bpf_buf[0]; // Put BPF in window for now
    windowIndex = (windowIndex + 1) % WINDOW_SIZE;



}


// Pan-Tompkins: 5-point derivative filter
float ECG::panTompkinsDerivative() {
    // Shift derivative buffer
    for (int i = DERIVATIVE_HISTORY - 1; i > 0; i--) {
        deriv_buf[i] = deriv_buf[i - 1];
    }
    deriv_buf[0] = ecg_bpf_buf[0];
    
    // Calculate 5-point derivative (causal version)
    float deriv = (-deriv_buf[4] - 2.0f * deriv_buf[3] + 2.0f * deriv_buf[1] + deriv_buf[0]) / (8.0f);
    return deriv;
}






void ECG::detectRPeak() {
// Robust peak detection state machine
    switch(peak_state){
        // Precondition that buffers and filters are intialized
        case INIT:
            // This state is to allow initial filter fill not to skew thresholds in learning phase
            if(nsamp < 1000){
                // LET EVERYTHING STABILIZE
            } else {
                peak_state = LEARNING_P1;
                nsamp = 0;
            }
        break;
        case LEARNING_P1:
            // LEARNING PHASE 1 measure max values over 2s
            
            if(curr_integrated > max_int){
                max_int = curr_integrated;
            }
            if(ecg_bpf_buf[0] > max_bpf){
                max_bpf = ecg_bpf_buf[0];
            }
            if(nsamp >= INIT_SAMPLES){
                // LEARNING PHASE 2 Initialize thresholds on first few samples
                spki = 0.35f * max_int; // These are unsure values for 
                npki = 0.5f * spki;
                threshold_i1 = npki + 0.25f*(spki-npki);
                threshold_i2 = threshold_i1*0.5; // Set noise threshold as half
                spkf = 0.125f * max_bpf;
                npkf = 0.5f * spkf;
                threshold_f1 = npkf + 0.25f*(spkf-npkf);
                threshold_f2 = threshold_f1*0.5;

                Serial.printf("Using thresholds:\n");
                Serial.printf("i1 = %.2f\n", threshold_i1);
                Serial.printf("i2 = %.2f\n", threshold_i2);
                Serial.printf("f1 = %.2f\n", threshold_f1);
                Serial.printf("f2 = %.2f\n", threshold_f2);
                 Serial.printf("Learning phase complete, beginning search...\n");
        
                peak_state = SEARCH_PEAK;
            }
            break;

        case SEARCH_PEAK:
            //First, check if you missed a peak
            if((nsamp - last_rr_index) > 1.66*avg_rr_nom && num_rr >= 2){ // Where avg_rr_int is avg samples of rr_int
                peak_state = SEARCH_BACK;
                Serial.printf("Missed peak!, entering searchback\n");
                // If missed too many times, just relearn.
                break;
            } 

            // If I didn't miss a peak, proceed search
            i_detected = (curr_integrated > threshold_i1);
            if(i_detected){
                // Integration detected above threshold, so peak found
                peak_value = curr_integrated;
                peak_index = nsamp;
                peak_state = PEAK_TRACKING;
                //Serial.printf("Found peak candidate from MWI\n");
            } else {
                if(curr_integrated > missed_peak_value){
                    missed_peak_value = curr_integrated; // Relative to MWI
                    missed_peak_index = nsamp;
                }
            }
        break;

        case PEAK_TRACKING:
        {
            // Currently tracking a peak
            static float peak_offset;
            if(curr_integrated >= threshold_i1){
                if(curr_integrated > peak_value){
                    peak_value = curr_integrated;
                    peak_index = nsamp;
                    //Serial.printf("Updating peak at index: %d\n", peak_index);
                    //marked = 100;
                }
            } else {
                // Done tracking peak, fell below threshold_i1
                // Now validate peak against BPF to see if it is a QRS complex
                // Offsets
                int offset_max = nsamp-peak_index;
                int deriv_delay = (DERIVATIVE_HISTORY - 1) / 2;
                int mwi_delay = (MWI_WINDOW_SIZE - 1) / 2;
                int total_offset = (offset_max + mwi_delay + deriv_delay);
                float curr_peak_bpf = ecg_bpf_buf[total_offset];
                Serial.printf("Total offset for BPF: %d\n", total_offset);
                int search_window = 5; // search 5 samples each side
                int max_bpf_index = total_offset;
                //curr_peak should be max, but let's search around just to make sure
                for(uint32_t i=total_offset-search_window; i<=(total_offset+search_window); i++){
                    if(i>=0 && i<BPF_SIZE){ // ensure it's not out of bounds
                        if(fabsf(curr_peak_bpf) < ecg_bpf_buf[i]){
                            curr_peak_bpf = ecg_bpf_buf[i];
                            max_bpf_index = i;
                        }
                    }
                }
                Serial.printf("Final bpf offset index: %d\n",  max_bpf_index);
                if(fabsf(curr_peak_bpf) >= threshold_f1){
                    // Second BPF buffer affirms QRS peak based on threshold
                    int refined_peak_index = (nsamp-1) - max_bpf_index;
                    int total_offset_slope = (offset_max + (MWI_WINDOW_SIZE-1)/2);
                    float curr_max_slope = ecg_sq_buf[total_offset_slope];
                    int search_window_slope = 10;
                    uint32_t curr_rr = refined_peak_index - last_rr_index;
                    // Find current slope
                    for(int i=total_offset_slope-search_window_slope; i<search_window_slope+total_offset_slope; i++){
                        if(i>=0 && i<74){
                            if(ecg_sq_buf[i] > curr_max_slope){
                                curr_max_slope = ecg_sq_buf[i];
                            }
                        }
                    }
                    // Now use it in detection of rejection of T-wave
                    if(curr_rr <= SOFT_RR_SAMPLES && curr_max_slope < 0.5*prev_slope){
                        // This is a T-wave
                        Serial.printf("Beat rejected, detected as T-wave signal.\n");
                        
                        peak_state = SEARCH_PEAK;
                        return;
                    } else { // Else, cleared slope check OR not in potential T-wave period
                        // This is a peak!
                        num_rr++;
                       Serial.printf("Found peak! at index = %d\n", refined_peak_index);
                        marked = 50;
                        
                        spki = 0.125*peak_value + 0.875*spki;
                        spkf = 0.125*curr_peak_bpf + 0.875*spkf;
                        threshold_i1 = npki + 0.25*(spki-npki);
                        threshold_i2 = threshold_i1*0.5;
                        threshold_f1 = npkf + 0.25*(spkf-npkf);
                        threshold_f2 = threshold_f1*0.5;
                        missed_peak_value = 0;
                        missed_peak_index = 0;
                        prev_slope = curr_max_slope;
                        last_rr_index = refined_peak_index;

                        Serial.printf("Using new thresholds:\n");
                        Serial.printf("i1 = %.2f\n", threshold_i1);
                        Serial.printf("i2 = %.2f\n", threshold_i2);
                        Serial.printf("f1 = %.2f\n", threshold_f1);
                        Serial.printf("f2 = %.2f\n", threshold_f2);
                        
                        if(num_rr != 1){
                            

                            if(curr_rr < avg_rr_recent*1.66){ // Normal beat
                                // Normal value, so put in recent normal buffer
                                rr_intervals_recent[rr_count_recent % RR_BUF_SIZE] = curr_rr;
                                int count = rr_count_recent < RR_BUF_SIZE ? rr_count_recent+1 : RR_BUF_SIZE;
                                uint32_t rr_sum = 0;
                                for(int i = 0; i < count; i++){
                                    rr_sum += rr_intervals_recent[i];
                                }
                                avg_rr_recent = rr_sum / count; // Update average  
                                rr_count_recent++;
                            }
                            // Store all (unconditional 8 previous beats) in nominal buffer
                            rr_intervals_nom[rr_count_nom % RR_BUF_SIZE] = (float)curr_rr;
                            int count = rr_count_nom < RR_BUF_SIZE ? rr_count_nom+1 : RR_BUF_SIZE;
                            float rr_sum = 0;
                            for(int i = 0; i < count; i++){
                                rr_sum += rr_intervals_nom[i];
                            }
                            avg_rr_nom = rr_sum / count; // Update average
                            rr_count_nom++;
                        }
                        
                        
                        Serial.printf("Current rr_interval : %.2f BPM\n", (60.0f/((curr_rr*3.125f)/1000.0f))); // To get ms
                        peak_state = REFRACTORY; // Wait period
                    }
                } else {
                    // Else, failed BPF affirmation, so update noise
                    Serial.printf("Failed 2nd BPF threshold, not high enough to meet threshold: %.2f\n", threshold_f1);
                    Serial.printf("With BPF value: %.2f\n", curr_peak_bpf);
                    npki = 0.125*peak_value + 0.875*npki;
                    npkf = 0.125*abs(curr_peak_bpf) + 0.875*npkf;
                    threshold_i1 = npki + 0.25*(spki-npki);
                    threshold_i2 = threshold_i1*0.5;
                    threshold_f1 = npkf + 0.25*(spkf-npkf);
                    threshold_f2 = threshold_f1*0.5;

                    // Also maintain a missed_peak_value just in case we need it
                    if(peak_value > missed_peak_value){
                        missed_peak_value = peak_value; // Relative to MWI
                        missed_peak_index = peak_index;
                        Serial.printf("Updating missed peak value on failed BPF threshold: %.2f, at index: %d\n", missed_peak_value, missed_peak_index);
                    }
                    peak_state = SEARCH_PEAK;
                }
                
            }
        }
        break;

        case REFRACTORY:
        {
            // Refractory wait (Not physiologically possible to have a 300 BPM...)
            if(wait_counter < MIN_RR_SAMPLES){ // 40 samples at 200Hz = 200ms
                wait_counter++;
                return;
            } else if(wait_counter == MIN_RR_SAMPLES){
                // GO TO SEARCH PEAK STATE, done with wait period
                wait_counter = 0;
                peak_state = SEARCH_PEAK;
            }
        }
        break;

        case SEARCH_BACK:
        {
            // Case if we missed a beat
            Serial.printf("Missed peak value: %.2f\n", missed_peak_value);
            if(missed_peak_value >= threshold_i2){ // Relaxed threshold
                // We'll call this a peak
                Serial.printf("QRS confirmed by SEARCH_BACK, we missed potential sample\n");
                // Update integration thresholds
                threshold_i1 = npki + 0.25*(spki-npki);
                threshold_i2 = threshold_i1*0.5;
                spki = 0.25*missed_peak_value + 0.75*spki;
                
                int offset_missed = nsamp - missed_peak_index; // How much we back up to MWI peak value
                if(offset_missed > WINDOW_SIZE * 0.8){ // Make sure it's in an acceptable range
                    Serial.printf("SEARCH_BACK: Offset too large, %d too old, clearing\n", offset_missed);
                    missed_peak_value = 0;
                    missed_peak_index = 0;
                    peak_state = SEARCH_PEAK;
                    return;
                }
                int deriv_delay = (DERIVATIVE_HISTORY - 1) / 2;
                int mwi_delay = (MWI_WINDOW_SIZE - 1) / 2;
                int total_missed_offset = (offset_missed + mwi_delay + deriv_delay); // How much we back up to get to BPF peak index
                float curr_peak_missed_bpf = -__FLT_MAX__; // removing adding offset to buffer? Try only in window buffer
                Serial.printf("offset_missed (index for curr_peak_missed_bpf): %d\n", total_missed_offset);
                // Missed offset above is typically larger than our filtered BPF buffer, so use window, larger buffer
                int search_window_missed = 5;
                int max_bpf_missed_index = total_missed_offset;
                for(uint32_t i = total_missed_offset-search_window_missed; i < total_missed_offset+search_window_missed && i < WINDOW_SIZE; i++) {
                    int curr = (windowIndex - i - 1 + WINDOW_SIZE) % WINDOW_SIZE;
                    if(windowBuffer[curr] > curr_peak_missed_bpf) {
                        curr_peak_missed_bpf = windowBuffer[curr];
                        max_bpf_missed_index = i;
                    }
                }
                Serial.printf("Current BPF filtered value & index (missed): %.2f, %d\n", curr_peak_missed_bpf, max_bpf_missed_index);
                if(fabsf(curr_peak_missed_bpf) >= threshold_f2){
                    // Cross check BPF value to see if above relaxed threshold
                    // Confirmed peak!
                    num_rr++;
                    Serial.printf("CONFIRMED MISSED PEAK!\n");
                    int refined_missed_p_index = (nsamp-1) - max_bpf_missed_index;
                    int curr_missed_rr = refined_missed_p_index - last_rr_index;
                    last_rr_index = refined_missed_p_index; // Update previous
                    Serial.printf("Current missed RR interval: %.2f BPM\n", (60.0f/((curr_missed_rr*3.125f)/1000.0f)));

                    missed_peak_value = -__FLT_MAX__;
                    missed_peak_index = nsamp; // maybe this is right?
                    if(num_rr != 1){
                        if(curr_missed_rr < avg_rr_recent*1.66){ // Normal beat
                            // Normal value, so put in recent normal buffer
                            rr_intervals_recent[rr_count_recent % RR_BUF_SIZE] = curr_missed_rr;
                            int count = rr_count_recent < RR_BUF_SIZE ? rr_count_recent+1 : RR_BUF_SIZE;
                            uint32_t rr_sum = 0;
                            for(int i = 0; i < count; i++){
                                rr_sum += rr_intervals_recent[i];
                            }
                            avg_rr_recent = rr_sum / count; // Update average
                            rr_count_recent++;
                        } 
                        // Store all (unconditional 8 previous beats) in nominal buffer
                        rr_intervals_nom[rr_count_nom % RR_BUF_SIZE] = curr_missed_rr;
                        int count = rr_count_nom < RR_BUF_SIZE ? rr_count_nom+1 : RR_BUF_SIZE;
                        uint32_t rr_sum = 0;
                        for(int i = 0; i < count; i++){
                            rr_sum += rr_intervals_nom[i];
                        }
                        avg_rr_nom = rr_sum / count; // Update average
                        rr_count_nom++;
                    }
                }
                peak_state = SEARCH_PEAK;
            }
            peak_state = SEARCH_PEAK;
            break;
        }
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



void ECG::sendSerialECG(uint32_t timestamp, int32_t bpf_filt, int32_t raw, int32_t integrated, int32_t marked){
  msg[0] = 0x55; // Header

  msg[1] = (uint8_t)(timestamp & 0xFF);
  msg[2] = (uint8_t)((timestamp >> 8) & 0xFF);
  msg[3] = (uint8_t)((timestamp >> 16) & 0xFF);
  msg[4] = (uint8_t)((timestamp >> 24) & 0xFF);

  msg[5] = (uint8_t)(bpf_filt & 0xFF);
  msg[6] = (uint8_t)((bpf_filt >> 8) & 0xFF);
  msg[7] = (uint8_t)((bpf_filt >> 16) & 0xFF);
  msg[8] = (uint8_t)((bpf_filt >> 24) & 0xFF);

  msg[9] = (uint8_t)(raw & 0xFF);
  msg[10] = (uint8_t)((raw >> 8) & 0xFF);
  msg[11] = (uint8_t)((raw >> 16) & 0xFF);
  msg[12] = (uint8_t)((raw >> 24) & 0xFF);

  msg[13] = (uint8_t)(integrated & 0xFF);
  msg[14] = (uint8_t)((integrated >> 8) & 0xFF);
  msg[15] = (uint8_t)((integrated >> 16) & 0xFF);
  msg[16] = (uint8_t)((integrated >> 24) & 0xFF);

  msg[17] = (uint8_t)(marked & 0xFF);
  msg[18] = (uint8_t)((marked >> 8) & 0xFF);
  msg[19] = (uint8_t)((marked >> 16) & 0xFF);
  msg[20] = (uint8_t)((marked >> 24) & 0xFF);


  msg[SERIAL_LENGTH-1] = msg[1];
  for(int i=2; i<SERIAL_LENGTH-1; i++){
    msg[SERIAL_LENGTH-1] = (byte) (msg[SERIAL_LENGTH-1] + msg[i]);
  }

  Serial.write(msg, SERIAL_LENGTH);

  Serial.flush();

}
