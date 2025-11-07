#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <stdint.h>

#define PPG_DER_THRESHOLD -200
#define NA 3
#define numCoefficients 72

float B[72] = {
    0.0001746267517,0.0003200988867,0.0005285800435,0.0007250130875,0.0008292720886,
  0.0007473111036,0.0003963435884,-0.0002622219326,-0.001190433162,-0.002253395738,
  -0.003220523242, -0.00379613624,-0.003680265974, -0.00265072193,-0.0006500149611,
   0.002145466628, 0.005298659671,  0.00814591255, 0.009898805059, 0.009805285372,
   0.007344256155, 0.002413703594,-0.004533523228, -0.01244835369,  -0.0197660476,
   -0.02461261675, -0.02511323988, -0.01975254714,-0.007718846668,  0.01083996333,
    0.03471028432,  0.06169278175,  0.08886901289,   0.1130174324,   0.1311094016,
     0.1407961398,   0.1407961398,   0.1311094016,   0.1130174324,  0.08886901289,
    0.06169278175,  0.03471028432,  0.01083996333,-0.007718846668, -0.01975254714,
   -0.02511323988, -0.02461261675,  -0.0197660476, -0.01244835369,-0.004533523228,
   0.002413703594, 0.007344256155, 0.009805285372, 0.009898805059,  0.00814591255,
   0.005298659671, 0.002145466628,-0.0006500149611, -0.00265072193,-0.003680265974,
   -0.00379613624,-0.003220523242,-0.002253395738,-0.001190433162,-0.0002622219326,
  0.0003963435884,0.0007473111036,0.0008292720886,0.0007250130875,0.0005285800435,
  0.0003200988867,0.0001746267517
};  // Fpass = 10Hz, Fstop = 20Hz @ Fs = 200Hz, FIR LPF


// Global vars
FILE *outFile;
FILE *inFile;
int32_t sample;

uint32_t nsamp = 0;
enum ProcStateECG { INIT_PPG, 
                    SEARCH_PEAK_PPG, 
                    PEAK_CANDIDATE_PPG } procState;

int32_t candidatePulseWidth;
float currentMaxDiff;       // current most negative derivative
uint32_t indMaxDiff;        // index of current most negative derivative
uint32_t lastindMaxDiff;    // index of last most negative derivative
uint16_t RRinterval;       // latest RR interval in ms
uint32_t t_pulse_start;
uint32_t t_pulse_mid;
uint32_t t_pulse_end;
int32_t pulse_height;
int32_t pulse_width;
uint32_t fsInterval = 200; // Running at 200Hz
uint16_t windowIndex = 0;
const uint16_t WINDOW_SIZE = 250;
bool heartbeat;
// Buffers
float history[numCoefficients];
float filteredSample[numCoefficients];
float filtDerivative[NA];
float windowBuffer[250]; // Save around a second and change bigger history
uint32_t featureBuffer[7304];
uint32_t filteredTotal[7304];
uint32_t derivativeTotal[7304];
<<<<<<< HEAD
int derivBuffer[250];
=======



>>>>>>> c41716772c5915a12bd28bba96851208cf595b39

// Function prototypes
void update_ppg();
void initFilters();
void firFilter();
void detectPeak();
void writeToCSV();

int main(void){
    inFile = fopen("ppg_test_data.csv", "r");
    if(!inFile){
        printf("Error reading file\n");
        return 1;
    }

    while(fscanf(inFile, "%d", &sample) != EOF){ // fscanf scans current value in file to variable ref
        update_ppg();
        nsamp++;
        filteredTotal[nsamp-1] = filteredSample[0];
    }
    writeToCSV();
    fclose(inFile);
}

void update_ppg(){
   firFilter();
   detectPeak(); // I think do all parameter extraction here?
}

void detectPeak() {

    
    derivativeTotal[nsamp] = filtDerivative[0];
    //Serial.printf(">Derivative:%.2f\n", filtDerivative[0]);
    heartbeat = false;


    switch(procState) {
        case INIT_PPG:
            if (filtDerivative[0] < PPG_DER_THRESHOLD && filtDerivative[1] > PPG_DER_THRESHOLD && nsamp > 100) { // Cut off first 100 noise from filter transients?
                procState = SEARCH_PEAK_PPG;
                currentMaxDiff = filtDerivative[0];
                indMaxDiff = nsamp;
            }
        break;

        case SEARCH_PEAK_PPG:
            if (filtDerivative[0] <= PPG_DER_THRESHOLD && filtDerivative[1] > PPG_DER_THRESHOLD) {
                indMaxDiff = nsamp;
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
                    indMaxDiff = nsamp;
                }
            } else {
                if (candidatePulseWidth >= 2) { // Changed to 1, in our case looks like it might not be >=2?
                    RRinterval = (indMaxDiff - lastindMaxDiff) * fsInterval;
                    printf("Last peak index: %d\n", lastindMaxDiff);
                    lastindMaxDiff = indMaxDiff;
                    heartbeat = true;
                    int32_t temp_deriv;
                    
                    printf("Peak index: %d\n", indMaxDiff);
                    
                    for(int i=0; i<250; i++){
                        // Go backwards and find the last 0 derivative crossing
                        
                        if(derivBuffer[i] < 0.01 && derivBuffer[i] > -0.01  && nsamp > 250){
                            printf("Found the pulse start!\n");
                            printf("Derivative Buffer: %d\n", derivBuffer[i]);
                            printf("Index of buffer: %d\n", i);
                            featureBuffer[nsamp-i-1] = 400000;
                            printf("Feature Buffer backed up index: %d\n", nsamp-i-1);
                            printf("Feature Buffer end of peak index: %d\n", nsamp-1);
                            
                            break;
                        }
                    }
                    
                }
                procState = SEARCH_PEAK_PPG;
            }
        break;
    }      
}

void firFilter() {
    // shift history buffer
    for (int i = numCoefficients - 1; i > 0; i--) {
        history[i] = history[i - 1];
    }
    
    history[0] = (float)sample;


    // shift filtered output
    for (int i = numCoefficients - 1; i > 0; i--) {
        filteredSample[i] = filteredSample[i - 1];
    }

    float sum = 0;
    for (int i = 0; i < numCoefficients; i++) {
        sum += B[i] * history[i];
    }
    filteredSample[0] = sum;

    // Compute Derivative
    filtDerivative [1] = filtDerivative[0];
    filtDerivative[0] = filteredSample[0] - filteredSample[1];
    for (int i = 249; i > 0; i--) {
        derivBuffer[i] = derivBuffer[i - 1]; 
    }
<<<<<<< HEAD
    derivBuffer[0] = filtDerivative[0]; // Maintain larger buffer
   // printf("Derivative Buffer: %d\n", derivBuffer[0]);

=======
    derivBuffer[0] = filtDerivative[0];
>>>>>>> c41716772c5915a12bd28bba96851208cf595b39
    // Also here put filteredSample into bigger windowBuffer for processing and transmission
    windowBuffer[windowIndex] = filteredSample[0];
    windowIndex = (windowIndex + 1) % 250;

    
}

void initFilters(){
    for(int i=0; i<numCoefficients; i++){
        history[i] = 0;
        filteredSample[i] = 0;
    }
    for(int i=0; i<NA; i++){
        filtDerivative[i] = 0;
    }
    for(int i=0; i<250; i++){
        derivBuffer[i] = 0;
    }
}

void writeToCSV(){
    // Write data to CSV so we can visualize it!
    #if !WRITE_RAW
    outFile = fopen("ppg_features.csv", "w+");
    #else
    fptr = fopen("ecg_noisy.csv", "w+");
    #endif
    fprintf(outFile, "features");
    int i=0;

    #if !WRITE_RAW
    for(int i=0; i<nsamp; i++){
        fprintf(outFile, "%d\n", featureBuffer[i]);
    }

    #else
    for(int i=0; i<NUM_SAMPLES; i++){
        getvec(v);
        fprintf(fptr, "%d, %d\n", i, v[0]); // Just get first channel
    }
    printf("Wrote data to ppg_feature_output.csv\n");
    #endif
        
    fclose(outFile); // Close file
 
}