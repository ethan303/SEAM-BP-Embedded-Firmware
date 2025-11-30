#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <math.h>

#define MAX_SAMPLES 4000
#define numCoefficients 72
#define NA 3
#define fs 250
#define fsInterval (1000 / fs)
#define baselineWindow 128
#define PPG_DER_THRESHOLD -150

// Filter coefficients
float HP_B[72] = {
    -0.2540151927947,-0.009966904299866, -0.01018534549182, -0.01044874331632,
   -0.01070802045656,  -0.0110136857528, -0.01132552876764, -0.01170144070933,
   -0.01206059077225, -0.01249200467444, -0.01292886029757, -0.01341750651131,
   -0.01394555840803, -0.01451266090339, -0.01509645538478, -0.01581478553578,
   -0.01652656013465, -0.01741812223229, -0.01834042136991,  -0.0197319336217,
   -0.02071785588736, -0.02207682140593, -0.02376918589096, -0.02559452424089,
   -0.02782340965013,  -0.0304203544025, -0.03361799531323, -0.03753114421097,
   -0.04252232642677, -0.04904049206479,  -0.0579269065995, -0.07080744806139,
   -0.09099353706626,  -0.1273023788969,  -0.2122485375333,  -0.6366139835725,
     0.6366139835725,   0.2122485375333,   0.1273023788969,  0.09099353706626,
    0.07080744806139,   0.0579269065995,  0.04904049206479,  0.04252232642677,
    0.03753114421097,  0.03361799531323,   0.0304203544025,  0.02782340965013,
    0.02559452424089,  0.02376918589096,  0.02207682140593,  0.02071785588736,
     0.0197319336217,  0.01834042136991,  0.01741812223229,  0.01652656013465,
    0.01581478553578,  0.01509645538478,  0.01451266090339,  0.01394555840803,
    0.01341750651131,  0.01292886029757,  0.01249200467444,  0.01206059077225,
    0.01170144070933,  0.01132552876764,   0.0110136857528,  0.01070802045656,
    0.01044874331632,  0.01018534549182, 0.009966904299866,   0.2540151927947
}; // HPF: Sampling freq = 250 Hz, Fstop = 0.1 Hz, Fpass = 0.5 Hz

float LP_B[72] = {
  -0.009248581398734,-0.003947648393941,-0.004113531935583,-0.003722375404171,
  -0.002682902152646,-0.000959816105085, 0.001397513455473, 0.004264029956923,
   0.007429030682966,  0.01061881468404,  0.01349737738346,   0.0157163618411,
    0.01694474762019,  0.01692704267448,  0.01547691955422,  0.01256178274006,
   0.008310101184229, 0.002982504588544,-0.002972603165427,-0.009004845629786,
   -0.01445642479565, -0.01864963226512, -0.02092624229357, -0.02073013329964,
   -0.01765256875334,  -0.0115014719608,-0.002320462783878, 0.009584584582856,
     0.0236697367075,  0.03916152171694,  0.05514086891197,  0.07058644150985,
    0.08447222242538,  0.09584603710616,   0.1039105817679,   0.1080928358508,
     0.1080928358508,   0.1039105817679,  0.09584603710616,  0.08447222242538,
    0.07058644150985,  0.05514086891197,  0.03916152171694,   0.0236697367075,
   0.009584584582856,-0.002320462783878,  -0.0115014719608, -0.01765256875334,
   -0.02073013329964, -0.02092624229357, -0.01864963226512, -0.01445642479565,
  -0.009004845629786,-0.002972603165427, 0.002982504588544, 0.008310101184229,
    0.01256178274006,  0.01547691955422,  0.01692704267448,  0.01694474762019,
     0.0157163618411,  0.01349737738346,  0.01061881468404, 0.007429030682966,
   0.004264029956923, 0.001397513455473,-0.000959816105085,-0.002682902152646,
  -0.003722375404171,-0.004113531935583,-0.003947648393941,-0.009248581398734
}; // LPF: Sampling freq = 250 Hz, Fstop = 15 Hz, Fpass = 12 Hz, density factor = 100

// global variables
int32_t rawData[MAX_SAMPLES];
float hpfOutput[MAX_SAMPLES];
float filteredData[MAX_SAMPLES];
float derivativeData[MAX_SAMPLES];
int peakIndices[MAX_SAMPLES];
float peakValues[MAX_SAMPLES];
int maxSlopeIndices[MAX_SAMPLES];
float maxSlopeValues[MAX_SAMPLES];
int dicroticNotchIndices[MAX_SAMPLES];
float dicroticNotchValues[MAX_SAMPLES];
int numPeaks = 0;
int numMaxSlopes = 0;
int numDicroticNotches = 0;

// PPG feature storage
float peakTimes[MAX_SAMPLES];                   // Time of peak (ms)
float maxDerivativeTimes[MAX_SAMPLES];          // Time of max derivative (ms)
float pulseWidths[MAX_SAMPLES];                 // Pulse width (ms)
float pulseHeights[MAX_SAMPLES];                // Pulse height (amplitude)
float dicroticNotchTimes[MAX_SAMPLES];          // Time of dicrotic notch (ms)
float dicroticNotchAmplitudes[MAX_SAMPLES];     // Amplitude of dicrotic notch

// filter buffers
float history[72];
float hpfHistory[72];
float hpfOutputBuffer[72];
float filteredSample[72];
float filtDerivative[NA];

// peak detection state
enum ProcStateECG { 
    INIT_PPG, 
    SEARCH_PEAK_PPG, 
    PEAK_CANDIDATE_PPG } procState;
int32_t candidatePulseWidth;
float currentMaxDiff;
uint32_t indMaxDiff;
uint32_t lastindMaxDiff;
uint32_t lastPeakTimestamp = 0;  
uint32_t numSamp = 0;
float peak = 0;
const uint32_t MIN_PEAK_INTERVAL_SAMPLES = 60;  // 60 samples = 240 ms at 250 Hz

// track all maximum negative derivatives
uint32_t currentMaxSlopeIndex = 0;
float currentMaxSlopeValue = 0;
bool trackingMaxSlope = false;

// track zero crossings before peaks
int zeroCrossingIndices[MAX_SAMPLES];
int numZeroCrossings = 0;
uint32_t lastZeroCrossingIndex = 0;  
const uint32_t MIN_ZERO_CROSSING_INTERVAL = 60;     // Minimum samples between zero crossings
const float MIN_PREV_DERIVATIVE_VALUE = 1.0f;       // Previous derivative must be at least this value
const float MIN_DERIVATIVE_DIFF = 20;               // Minimum absolute difference between consecutive derivatives

// dicrotic notch detection parameters
const uint32_t DICROTIC_NOTCH_SEARCH_BEFORE = 20;   // Search this many samples before zero crossing
const uint32_t DICROTIC_NOTCH_SEARCH_WINDOW = 15;   // Search window size (total = BEFORE + WINDOW samples before zero crossing)


void hpfFilter(int32_t rawSample);
void lpfFilter();
void detectPeak();
void detectDicroticNotch(uint32_t zeroCrossingIndex, int numSamples);
void extractPPGFeatures(int numSamples);
int readCSV(const char* filename, int32_t* data, int maxSamples);


int main(int argc, char* argv[]) {
    const char* inputFile = "ppg_real_data_RAW.csv";
    const char* outputFile = "ppg_processed_results.csv";
    
    if (argc > 1) {
        inputFile = argv[1];
    }
    
    printf("Reading PPG test data from: %s\n", inputFile);
    int numSamples = readCSV(inputFile, rawData, MAX_SAMPLES);
    
    if (numSamples <= 0) {
        fprintf(stderr, "Error: Could not read data from %s\n", inputFile);
        return 1;
    }
    
    printf("Read %d samples\n", numSamples);
    printf("Processing samples...\n");
    
    // initialize filter buffers
    for (int i = 0; i < 72; i++) {
        history[i] = 0;
        hpfHistory[i] = 0;
        hpfOutputBuffer[i] = 0;
        filteredSample[i] = 0;
    }
    for (int i = 0; i < NA; i++) {
        filtDerivative[i] = 0;
    }
    
    // initialize state
    procState = INIT_PPG;
    numSamp = 0;
    lastindMaxDiff = 0;
    
    // Process each sample
    for (int i = 0; i < numSamples; i++) {
        numSamp = i;

        
        // Apply filters (only after enough samples for filter initialization)
        if (i >= numCoefficients) {
            hpfFilter(rawData[i]);
            lpfFilter();
            detectPeak();
            
            // Store results
            hpfOutput[i] = hpfOutputBuffer[0];
            filteredData[i] = filteredSample[0];
            derivativeData[i] = filtDerivative[0];
        } else {
            // Initialize with zeros during filter startup
            hpfOutput[i] = 0;
            filteredData[i] = 0;
            derivativeData[i] = 0;
        }
    }
    
    printf("Processing complete. Detected %d peaks.\n", numPeaks);
    
    // Post-process to detect dicrotic notches before each zero crossing
    for (int i = 0; i < numZeroCrossings; i++) {
        detectDicroticNotch(zeroCrossingIndices[i], numSamples);
    }
    printf("Detected %d dicrotic notches.\n", numDicroticNotches);
    
    // Extract all PPG features
    extractPPGFeatures(numSamples);

    // Print signal statistics to understand derivative range
    float minFiltered = filteredData[numCoefficients];
    float maxFiltered = filteredData[numCoefficients];
    float minDeriv = derivativeData[numCoefficients];
    float maxDeriv = derivativeData[numCoefficients];
    for (int i = numCoefficients; i < numSamples; i++) {
        if (filteredData[i] < minFiltered) minFiltered = filteredData[i];
        if (filteredData[i] > maxFiltered) maxFiltered = filteredData[i];
        if (derivativeData[i] < minDeriv) minDeriv = derivativeData[i];
        if (derivativeData[i] > maxDeriv) maxDeriv = derivativeData[i];
    }
    
    // Write results to CSV
    FILE* outFile = fopen(outputFile, "w");
    if (!outFile) {
        fprintf(stderr, "Error: Could not open output file %s\n", outputFile);
        return 1;
    }
    
    // Write header
    fprintf(outFile, "Sample,Timestamp_ms,Raw_Value,HPF_Output,Filtered_Output,Derivative,Peak_Detected,MaxSlope_Detected,ZeroCrossing_Detected,DicroticNotch_Detected\n");
    
    // Write data
    for (int i = 0; i < numSamples; i++) {
        int isPeak = 0;
        int isMaxSlope = 0;
        int isZeroCrossing = 0;
        int isDicroticNotch = 0;
        for (int j = 0; j < numPeaks; j++) {
            if (peakIndices[j] == i) {
                isPeak = 1;
                break;
            }
        }
        for (int j = 0; j < numMaxSlopes; j++) {
            if (maxSlopeIndices[j] == i) {
                isMaxSlope = 1;
                break;
            }
        }
        for (int j = 0; j < numZeroCrossings; j++) {
            if (zeroCrossingIndices[j] == i) {
                isZeroCrossing = 1;
                break;
            }
        }
        for (int j = 0; j < numDicroticNotches; j++) {
            if (dicroticNotchIndices[j] == i) {
                isDicroticNotch = 1;
                break;
            }
        }
        
        float timestamp = (float)i * fsInterval;
        fprintf(outFile, "%d,%.2f,%d,%.4f,%.4f,%.4f,%d,%d,%d,%d\n",
                i, timestamp, rawData[i], hpfOutput[i], 
                filteredData[i], derivativeData[i], isPeak, isMaxSlope, isZeroCrossing, isDicroticNotch);
    }
    
    fclose(outFile);
    
    // Write peak information with all PPG features to separate file
    FILE* peakFile = fopen("ppg_peaks.csv", "w");
    if (peakFile) {
        fprintf(peakFile, "Peak_Index,Sample_Number,Peak_Value,TimeOfPeak_ms,TimeOfMaxDerivative_ms,MaxSlope_Value,PulseWidth_ms,PulseHeight,DicroticNotch_Time_ms,DicroticNotch_Value\n");
        for (int i = 0; i < numPeaks; i++) {
            // Find corresponding max slope value for this peak
            float maxSlopeVal = 0;
            for (int j = 0; j < numMaxSlopes; j++) {
                if (maxSlopeIndices[j] == peakIndices[i]) {
                    maxSlopeVal = maxSlopeValues[j];
                    break;
                }
            }
            fprintf(peakFile, "%d,%d,%.4f,%.2f,%.2f,%.4f,%.2f,%.4f,%.2f,%.4f\n", 
                    i, peakIndices[i], peakValues[i], 
                    peakTimes[i], maxDerivativeTimes[i], maxSlopeVal,
                    pulseWidths[i], pulseHeights[i],
                    dicroticNotchTimes[i], dicroticNotchAmplitudes[i]);
        }
        fclose(peakFile);
        printf("Peak information with PPG features written to: ppg_peaks.csv\n");
    }
    
    printf("Done!\n");
    return 0;
}

int readCSV(const char* filename, int32_t* data, int maxSamples) {
    FILE* file = fopen(filename, "r");
    if (!file) {
        fprintf(stderr, "Error: Could not open file %s\n", filename);
        return -1;
    }
    
    int count = 0;
    int value;
    
    // Read single column of integer values
    while (fscanf(file, "%d", &value) == 1 && count < maxSamples) {
        data[count++] = value;
    }
    
    fclose(file);
    printf("Read %d samples\n", count);
    return count;
}

void hpfFilter(int32_t rawSample) {
    // shift history buffer (raw input samples)
    for (int i = numCoefficients - 1; i > 0; i--) {
        history[i] = history[i - 1];
    }
    history[0] = (float)rawSample;
    
    // shift HPF output buffer
    for (int i = numCoefficients - 1; i > 0; i--) {
        hpfOutputBuffer[i] = hpfOutputBuffer[i - 1];
    }
    
    // apply high-pass filter on raw samples
    float sum = 0;
    for (int i = 0; i < numCoefficients; i++) {
        sum += HP_B[i] * history[i];
    }
    hpfOutputBuffer[0] = sum;
}

void lpfFilter() {
    // shift LPF history buffer (HPF output samples)
    for (int i = numCoefficients - 1; i > 0; i--) {
        hpfHistory[i] = hpfHistory[i - 1];
    }
    hpfHistory[0] = hpfOutputBuffer[0];  // Use latest HPF output as LPF input
    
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

void detectPeak() {
    filtDerivative[1] = filtDerivative[0];
    filtDerivative[0] = filteredSample[0] - filteredSample[1];
    
    // Track zero crossings (derivative crosses from positive to negative only)
    // A zero crossing from positive to negative indicates a peak location
    // Require that the absolute difference between current and previous derivative is at least MIN_PREV_DERIVATIVE_VALUE
    if (filtDerivative[0] < 0 && filtDerivative[1] >= MIN_PREV_DERIVATIVE_VALUE) {
        float derivDiff = fabsf(filtDerivative[1] - filtDerivative[0]);  // Absolute difference
        if (derivDiff >= MIN_DERIVATIVE_DIFF) {
            // Check if at least 60 samples have passed since the last zero crossing
            uint32_t timeSinceLastZeroCrossing = numSamp - lastZeroCrossingIndex;
            if (timeSinceLastZeroCrossing >= MIN_ZERO_CROSSING_INTERVAL || lastZeroCrossingIndex == 0) {
                // current derivative must be < 0 and previous must be >= MIN_PREV_DERIVATIVE_VALUE
                if (filtDerivative[0] < 0 && filtDerivative[1] >= MIN_PREV_DERIVATIVE_VALUE) {
                    // Zero crossing from positive to negative detected
                    if (numZeroCrossings < MAX_SAMPLES) {
                        zeroCrossingIndices[numZeroCrossings] = numSamp;
                        numZeroCrossings++;
                    }
                    lastZeroCrossingIndex = numSamp;  // Update last zero crossing
                }
            }
        }
    }
    peak = 0;
    
    switch(procState) {
        case INIT_PPG:
            if (filtDerivative[0] < PPG_DER_THRESHOLD) {
                procState = SEARCH_PEAK_PPG;
                currentMaxDiff = filtDerivative[0];
                indMaxDiff = numSamp;
            }
            break;
            
        case SEARCH_PEAK_PPG:
            if (filtDerivative[0] <= PPG_DER_THRESHOLD && filtDerivative[1] > PPG_DER_THRESHOLD) {
                indMaxDiff = numSamp;
                currentMaxDiff = filtDerivative[0];
                candidatePulseWidth = 1;
                procState = PEAK_CANDIDATE_PPG;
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
                if (candidatePulseWidth >= 1) {
                    // Check if at least 60 samples have passed since last peak
                    uint32_t timeSinceLastPeak = indMaxDiff - lastPeakTimestamp;
                    
                    if (timeSinceLastPeak >= MIN_PEAK_INTERVAL_SAMPLES || lastPeakTimestamp == 0) {
                        // Validate that the derivative at the peak location is actually negative
                        // Check both currentMaxDiff and the stored derivative value at indMaxDiff
                        if (currentMaxDiff < 0 && indMaxDiff < numSamp && derivativeData[indMaxDiff] < 0) {
                            peak = currentMaxDiff;
                            
                            // Find the first zero crossing before this peak
                            // Look for the most recent zero crossing that occurred before indMaxDiff
                            uint32_t zeroCrossingBeforePeak = 0;
                            for (int i = numZeroCrossings - 1; i >= 0; i--) {
                                if (zeroCrossingIndices[i] < indMaxDiff) {
                                    zeroCrossingBeforePeak = zeroCrossingIndices[i];
                                    break;
                                }
                            }
                            // Store peak information
                            if (numPeaks < MAX_SAMPLES && indMaxDiff < numSamp) {
                                peakIndices[numPeaks] = indMaxDiff;
                                // Get the filtered value at the peak index (indMaxDiff is the sample number)
                                peakValues[numPeaks] = filteredData[indMaxDiff];
                                numPeaks++;
                            }
                        }
                        
                        // Store maximum slope information (most negative derivative)
                        if (numMaxSlopes < MAX_SAMPLES) {
                            maxSlopeIndices[numMaxSlopes] = indMaxDiff;
                            maxSlopeValues[numMaxSlopes] = currentMaxDiff;  // Store the derivative value
                            numMaxSlopes++;
                        }
                        
                        lastindMaxDiff = indMaxDiff;
                        lastPeakTimestamp = indMaxDiff;  // Update last peak timestamp
                    }
                }
                procState = SEARCH_PEAK_PPG;
            }
            break;
    }
}

void detectDicroticNotch(uint32_t zeroCrossingIndex, int numSamples) {
    // Search for dicrotic notch BEFORE the zero crossing
    // The dicrotic notch appears as a local minimum in the derivative
    // It occurs about 20 samples before the zero crossing
    
    // Calculate search window: search backwards from zero crossing
    uint32_t searchEnd = zeroCrossingIndex;
    uint32_t searchStart;
    
    // Make sure we have enough samples before the zero crossing
    if (zeroCrossingIndex < DICROTIC_NOTCH_SEARCH_BEFORE + DICROTIC_NOTCH_SEARCH_WINDOW) {
        return;  // Not enough samples before zero crossing
    }
    
    // Search window: from (zeroCrossingIndex - BEFORE - WINDOW) to (zeroCrossingIndex - BEFORE)
    searchStart = zeroCrossingIndex - DICROTIC_NOTCH_SEARCH_BEFORE - DICROTIC_NOTCH_SEARCH_WINDOW;
    searchEnd = zeroCrossingIndex;
    
    // Make sure we don't go below array bounds
    if (searchStart >= (uint32_t)numSamples || searchEnd > (uint32_t)numSamples) {
        return;
    }
    if (searchStart < 1) {
        searchStart = 1;  // Need at least 1 sample before for local minimum check
    }
    
    // Find local minimum in derivative within search window
    float minDerivative = derivativeData[searchStart];
    uint32_t minIndex = searchStart;
    bool foundLocalMin = false;
    
    // Look for local minima (derivative value lower than neighbors)
    for (uint32_t i = searchStart + 1; i < searchEnd - 1 && i < (uint32_t)numSamples - 1; i++) {
        // Check if this is a local minimum
        if (derivativeData[i] < derivativeData[i-1] && derivativeData[i] < derivativeData[i+1]) {
            // This is a local minimum
            if (!foundLocalMin || derivativeData[i] < minDerivative) {
                minDerivative = derivativeData[i];
                minIndex = i;
                foundLocalMin = true;
            }
        }
    }
    
    // If we found a local minimum, store it as dicrotic notch
    if (foundLocalMin && numDicroticNotches < MAX_SAMPLES) {
        dicroticNotchIndices[numDicroticNotches] = minIndex;
        dicroticNotchValues[numDicroticNotches] = filteredData[minIndex];
        numDicroticNotches++;
    }
}

void extractPPGFeatures(int numSamples) {
    // Extract all PPG features for each detected peak
    for (int i = 0; i < numPeaks; i++) {
        uint32_t peakIndex = peakIndices[i];
        uint32_t maxDerivIndex = peakIndex;  // Max derivative is at the peak location
        
        // Find corresponding max derivative index and value
        float maxDerivValue = 0;
        for (int j = 0; j < numMaxSlopes; j++) {
            if (maxSlopeIndices[j] == peakIndex) {
                maxDerivIndex = maxSlopeIndices[j];
                maxDerivValue = maxSlopeValues[j];
                break;
            }
        }
        
        // 1. Time of peak
        peakTimes[i] = (float)peakIndex * fsInterval;
        
        // 2. Time of max derivative
        maxDerivativeTimes[i] = (float)maxDerivIndex * fsInterval;
        
        // 3. Find left and right zero crossings around max derivative for pulse width
        uint32_t leftZeroCrossing = 0;
        uint32_t rightZeroCrossing = 0;
        
        // Find left zero crossing (before max derivative)
        for (int j = numZeroCrossings - 1; j >= 0; j--) {
            if (zeroCrossingIndices[j] < maxDerivIndex) {
                leftZeroCrossing = zeroCrossingIndices[j];
                break;
            }
        }
        
        // Find right zero crossing (after max derivative)
        for (int j = 0; j < numZeroCrossings; j++) {
            if (zeroCrossingIndices[j] > maxDerivIndex) {
                rightZeroCrossing = zeroCrossingIndices[j];
                break;
            }
        }
        
        // Calculate pulse width: time between right and left zero crossings
        if (leftZeroCrossing > 0 && rightZeroCrossing > 0) {
            pulseWidths[i] = (float)(rightZeroCrossing - leftZeroCrossing) * fsInterval;
        } else {
            pulseWidths[i] = 0.0f;  // Invalid if zero crossings not found
        }
        
        // 4. Calculate pulse height: amplitude at left zero crossing - baseline
        // Baseline is the minimum value between previous peak and current peak
        float baseline = 0.0f;
        if (i > 0) {
            // Find minimum value between previous peak and current left zero crossing
            uint32_t prevPeakIndex = peakIndices[i-1];
            uint32_t searchStart = prevPeakIndex;
            uint32_t searchEnd = (leftZeroCrossing > 0) ? leftZeroCrossing : peakIndex;
            
            if (searchEnd > searchStart && searchEnd < (uint32_t)numSamples) {
                float minVal = filteredData[searchStart];
                for (uint32_t k = searchStart; k < searchEnd; k++) {
                    if (filteredData[k] < minVal) {
                        minVal = filteredData[k];
                    }
                }
                baseline = minVal;
            } else {
                // Fallback: use minimum in a window before left zero crossing
                if (leftZeroCrossing > 20) {
                    uint32_t windowStart = leftZeroCrossing - 20;
                    float minVal = filteredData[windowStart];
                    for (uint32_t k = windowStart; k < leftZeroCrossing; k++) {
                        if (k < (uint32_t)numSamples && filteredData[k] < minVal) {
                            minVal = filteredData[k];
                        }
                    }
                    baseline = minVal;
                }
            }
        } else {
            // For first peak, use minimum in a window before left zero crossing
            if (leftZeroCrossing > 20) {
                uint32_t windowStart = leftZeroCrossing - 20;
                float minVal = filteredData[windowStart];
                for (uint32_t k = windowStart; k < leftZeroCrossing; k++) {
                    if (k < (uint32_t)numSamples && filteredData[k] < minVal) {
                        minVal = filteredData[k];
                    }
                }
                baseline = minVal;
            }
        }
        
        // Pulse height = amplitude at left zero crossing - baseline
        if (leftZeroCrossing > 0 && leftZeroCrossing < (uint32_t)numSamples) {
            pulseHeights[i] = filteredData[leftZeroCrossing] - baseline;
        } else {
            pulseHeights[i] = 0.0f;  // Invalid if left zero crossing not found
        }
        
        // 5. Find dicrotic notch associated with this peak
        // Dicrotic notch occurs before the zero crossing that marks this peak
        dicroticNotchTimes[i] = 0.0f;
        dicroticNotchAmplitudes[i] = 0.0f;
        
        // Find the zero crossing that corresponds to this peak
        uint32_t peakZeroCrossing = 0;
        for (int j = 0; j < numZeroCrossings; j++) {
            // Zero crossing should be close to the peak (within a few samples)
            int diff = (int)zeroCrossingIndices[j] - (int)peakIndex;
            if (diff < 0) diff = -diff;  // Absolute value
            if (diff < 10) {
                peakZeroCrossing = zeroCrossingIndices[j];
                break;
            }
        }
        
        // Find dicrotic notch that occurs before this zero crossing
        if (peakZeroCrossing > 0) {
            for (int j = 0; j < numDicroticNotches; j++) {
                // Dicrotic notch should be before the zero crossing
                if (dicroticNotchIndices[j] < peakZeroCrossing && 
                    dicroticNotchIndices[j] > peakZeroCrossing - 50) {  // Within 50 samples
                    dicroticNotchTimes[i] = (float)dicroticNotchIndices[j] * fsInterval;
                    dicroticNotchAmplitudes[i] = dicroticNotchValues[j];
                    break;  // Take the first (closest) dicrotic notch
                }
            }
        }
    }
}

