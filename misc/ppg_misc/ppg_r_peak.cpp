#include <iostream>
#include <fstream>
#include <string>
#include <cstdint>
#include <cmath>

#define FS 100
#define BUF_SIZE 50000
#define BASELINE_WINDOW 25

#define NB 28
#define NA 3
#define MIN_PEAK_INTERVAL_SAMPLES 36
#define PPG_DER_THRESHOLD -150.0f
#define HISTORY_BUFFER_SIZE 1250

// LPF coefficients (from PPG.h B[])
static const float B_COEFF[NB] = {
    -0.002006653696f, -0.005975075532f, -0.003611062188f,  0.01062607672f,  0.01884616353f,
    -0.0009668574203f, -0.02431140281f,  -0.000889534771f,  0.04532999545f,  0.0189374499f,
    -0.07443191856f,  -0.05996578187f,   0.1688641608f,    0.4258316755f,    0.4258316755f,
     0.1688641608f,   -0.05996578187f,   -0.07443191856f,   0.0189374499f,   0.04532999545f,
    -0.000889534771f, -0.02431140281f,   -0.0009668574203f, 0.01884616353f,  0.01062607672f,
    -0.003611062188f, -0.005975075532f,  -0.002006653696f
};

enum ProcState { INIT_PPG, SEARCH_PEAK_PPG, PEAK_CANDIDATE_PPG };

float lp_history[NB];
float filteredSample[72];
float filtDerivative[NA];

uint64_t nsamp = 0;
ProcState procState = INIT_PPG;

int32_t candidatePulseWidth = 0;
float currentMaxDiff = 0.0f;
uint64_t indMaxDiff = 0;
uint64_t lastindMaxDiff = 0;
float currentMaxSlopeVal = 0.0f;
bool heartbeat = false;

uint64_t preZeroCrossInd = 0;
uint64_t postZeroCrossInd = 0;
float pulseStartVal = 0.0f;
uint64_t lastPulseStartIndex = 0;

float filteredHistory[HISTORY_BUFFER_SIZE];
float derivativeHistory[HISTORY_BUFFER_SIZE];
uint64_t historyTimestamps[HISTORY_BUFFER_SIZE];
uint16_t historyWriteIndex = 0;

// Large buffers: store every sample's filter output and TRUE peak spikes (raw-aligned)
int32_t x_buf[BUF_SIZE];   // raw
int32_t y_buf[BUF_SIZE];   // lpf
int32_t z_buf[BUF_SIZE];   // derivative
int32_t peak_spike_buf[BUF_SIZE];
#define PEAK_SPIKE_ACCEPTED  2000000
#define PEAK_SPIKE_REJECTED  500000
#define PEAK_SPIKE_INIT      1000000
int32_t phase_buf[BUF_SIZE];
int32_t baseline_buf[BUF_SIZE];
int64_t baseline_derivative_buf[BUF_SIZE];
int32_t baseline_win[BASELINE_WINDOW];
int n_baseline = 0;
int64_t sum_baseline = 0;

int64_t last_detected_peak_raw_index = -1;

float file_sample;

void lpFilter(float);
void update_baseline(void);
void detectPeak();
void update(float);

int main(){
    std::ifstream data_file("ppg_offline_data_in.csv");

    if(!data_file.is_open()){
        std::cerr << "Error opening data file!" << std::endl;
        return -1;
    }

    for (int i = 0; i < BUF_SIZE; i++) {
        x_buf[i] = 0;
        y_buf[i] = 0;
        z_buf[i] = 0;
        peak_spike_buf[i] = 0;
        phase_buf[i] = 0;
        baseline_buf[i] = 0;
        baseline_derivative_buf[i] = 0;
    }

    while(data_file >> file_sample){
        update(file_sample);
    }

    uint64_t N = (nsamp < (uint64_t)BUF_SIZE) ? nsamp : (uint64_t)BUF_SIZE;
    std::ofstream buf_file("ppg_r_peak_filter_buffers.csv");
    if (buf_file.is_open()) {
        buf_file << "sample_index,x,y,z,peak_spike,phase,baseline,baseline_derivative\n";
        for (uint64_t i = 0; i < N; i++)
            buf_file << (i+1) << "," << x_buf[i] << "," << y_buf[i] << "," << z_buf[i] << "," << peak_spike_buf[i] << "," << phase_buf[i] << "," << baseline_buf[i] << "," << baseline_derivative_buf[i] << "\n";
        buf_file.close();
        std::cout << "Wrote " << N << " samples to ppg_r_peak_filter_buffers.csv (x=raw, y=lpf, z=derivative, peak_spike, phase, baseline, baseline_derivative). phase: 0=INIT 1=SEARCH_PEAK 2=PEAK_CANDIDATE. peak_spike: 0=none " << PEAK_SPIKE_INIT << "=init " << PEAK_SPIKE_REJECTED << "=rejected " << PEAK_SPIKE_ACCEPTED << "=accepted. baseline: windowed mean of LPF per non-overlapping " << BASELINE_WINDOW << "-sample block. baseline_derivative: abs(diff) between blocks.\n";
    }

    return 0;
}


void update_baseline(void) {
    // Windowed baseline: non-overlapping 25-sample blocks. One mean per block -> step plot.
    // Use LPF output filteredSample[0] so baseline tracks DC/low-frequency level.
    static int32_t bl_prev = 0;
    int32_t cur = (int32_t)filteredSample[0];
    if (n_baseline < BASELINE_WINDOW) {
        baseline_win[n_baseline] = cur;
        sum_baseline += cur;
        n_baseline++;
        if (n_baseline == BASELINE_WINDOW) {
            int32_t bl = (int32_t)(sum_baseline / BASELINE_WINDOW);
            int32_t bl_diff = bl - bl_prev;

            uint64_t start = (nsamp >= (uint64_t)BASELINE_WINDOW) ? (nsamp - BASELINE_WINDOW) : 0;
            uint64_t end = nsamp;
            if (end > (uint64_t)BUF_SIZE) end = BUF_SIZE;
            for (uint64_t i = start; i < end; i++)
                baseline_buf[i] = bl;
            for (uint64_t i = start; i < end; i++)
                baseline_derivative_buf[i] = (bl_diff >= 0) ? bl_diff : -bl_diff;

            n_baseline = 0;
            sum_baseline = 0;
            bl_prev = bl;
        }
    }
}

void lpFilter(float input){
    for (int i = NB - 1; i > 0; i--) {
        lp_history[i] = lp_history[i - 1];
        filteredSample[i] = filteredSample[i - 1];
    }
    lp_history[0] = input;
    float sum = 0;
    for (int i = 0; i < NB; i++)
        sum += B_COEFF[i] * lp_history[i];
    filteredSample[0] = sum;
}

void update(float incoming_sample){
    lpFilter(incoming_sample);
    nsamp++;

    filtDerivative[1] = filtDerivative[0];
    filtDerivative[0] = filteredSample[0] - filteredSample[1];
    if (filtDerivative[0] > 0) filtDerivative[0] = 0;

    if (nsamp <= (uint64_t)BUF_SIZE) {
        x_buf[nsamp - 1] = (int32_t)incoming_sample;
        y_buf[nsamp - 1] = (int32_t)filteredSample[0];
        z_buf[nsamp - 1] = (int32_t)filtDerivative[0];
        peak_spike_buf[nsamp - 1] = 0;
    }

    filteredHistory[historyWriteIndex] = filteredSample[0];
    derivativeHistory[historyWriteIndex] = filtDerivative[0];
    historyTimestamps[historyWriteIndex] = nsamp;
    historyWriteIndex = (historyWriteIndex + 1) % HISTORY_BUFFER_SIZE;

    last_detected_peak_raw_index = -1;
    detectPeak();
    if (last_detected_peak_raw_index >= 0 && last_detected_peak_raw_index < BUF_SIZE)
        peak_spike_buf[last_detected_peak_raw_index] = PEAK_SPIKE_ACCEPTED;

    update_baseline();

    if (nsamp <= (uint64_t)BUF_SIZE && nsamp > 0) {
        phase_buf[nsamp - 1] = (int32_t)procState * 1000000;
    }
}

void detectPeak(){
    if (nsamp < 2) return;

    switch (procState) {
        case INIT_PPG:
            if (filtDerivative[0] <= PPG_DER_THRESHOLD && filtDerivative[1] > PPG_DER_THRESHOLD) {
                currentMaxDiff = filtDerivative[0];
                indMaxDiff = nsamp;
                candidatePulseWidth = 1;
                currentMaxSlopeVal = filteredSample[0];
                procState = PEAK_CANDIDATE_PPG;
            }
            break;

        case SEARCH_PEAK_PPG:
            if (heartbeat && filtDerivative[0] >= 0.0f && filtDerivative[1] < 0.0f) {
                postZeroCrossInd = nsamp;
                heartbeat = false;
            }
            if (filtDerivative[0] <= PPG_DER_THRESHOLD && filtDerivative[1] >= PPG_DER_THRESHOLD) {
                indMaxDiff = nsamp;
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
                    indMaxDiff = nsamp;
                }
            } else {
                if (candidatePulseWidth >= 4) {
                    uint64_t timeSinceLastMaxDiff = (lastindMaxDiff == 0) ? 999999 : (indMaxDiff - lastindMaxDiff);
                    if (timeSinceLastMaxDiff >= (uint64_t)MIN_PEAK_INTERVAL_SAMPLES || lastindMaxDiff == 0) {
                        int startIndex = (int)indMaxDiff;
                        int samplesAgoStart = 0;

                        for (int i = 0; i < 50; i++) {
                            int histIdx = (historyWriteIndex - i - 1 + HISTORY_BUFFER_SIZE) % HISTORY_BUFFER_SIZE;
                            if (derivativeHistory[histIdx] >= 0.0f) {
                                samplesAgoStart = i;
                                startIndex = (int)nsamp - i;
                                pulseStartVal = filteredHistory[histIdx];
                                break;
                            }
                        }

                        preZeroCrossInd = (uint64_t)startIndex;
                        lastindMaxDiff = indMaxDiff;
                        heartbeat = true;

                        last_detected_peak_raw_index = (int64_t)indMaxDiff - 1;
                        if (last_detected_peak_raw_index < 0) last_detected_peak_raw_index = 0;

                        int64_t rr_samples = 0;
                        if (lastPulseStartIndex != 0)
                            rr_samples = (int64_t)indMaxDiff - (int64_t)lastPulseStartIndex;
                        lastPulseStartIndex = indMaxDiff;

                        uint64_t rr_ms = (rr_samples > 0) ? (uint64_t)(rr_samples * 1000 / FS) : 0;
                        std::cout << "PPG Peak detected at sample " << nsamp << " (raw-aligned index " << last_detected_peak_raw_index << ") RR interval " << rr_samples << " samples (" << rr_ms << " ms)." << std::endl;
                    } else {
                        int64_t rejected_raw = (int64_t)indMaxDiff - 1;
                        if (rejected_raw >= 0 && rejected_raw < BUF_SIZE)
                            peak_spike_buf[rejected_raw] = PEAK_SPIKE_REJECTED;
                    }
                }
                procState = SEARCH_PEAK_PPG;
            }
            break;
    }
}
