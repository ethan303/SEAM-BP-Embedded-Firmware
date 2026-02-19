%% ppg_peak_detect.m
%  Offline MATLAB replica of the PPG.cpp peak detection algorithm.
%  Reads a CSV and runs the same state-machine as the embedded code.
%
%  Usage:
%    1. Set csvFile to your data path
%    2. Set wavelengthCol to choose which wavelength (4=950nm, 5=810nm, 6=670nm)
%    3. Set preFiltered:
%         true  -> debug CSV (data already LP-filtered via MQTT)
%         false -> raw ADC CSV (apply LP filter first)
%    4. Run the script. Sampling rate is auto-detected from CSV timestamps.

clear; clc; close all;

%% ===================== USER CONFIG =====================
csvFile        = '../gateway_src/exp1_10mm.csv';
wavelengthCol  = 4;             % 4=950nm, 5=810nm, 6=670nm
preFiltered    = false;         % true for MQTT debug CSV, false for raw ADC

% Set to [] for auto-threshold, or override manually
PPG_DER_THRESHOLD = [];

MIN_CANDIDATE_WIDTH       = 4;
BACKWARD_SEARCH_RANGE     = 50;
%% =======================================================

%% Read CSV
opts = detectImportOptions(csvFile, 'NumHeaderLines', 0);
data = readtable(csvFile, opts);
wavelengthNames = {'950nm', '810nm', '670/770nm'};
wlName = wavelengthNames{wavelengthCol - 3};
rawSignal = data{:, wavelengthCol};
N = length(rawSignal);

%% Auto-detect sampling rate from PPG timestamp column (column 3)
ppgTimestamps = data{:, 3};
dtVec = diff(ppgTimestamps);
dtVec = dtVec(dtVec > 0);              % ignore zero/negative gaps
medianDt = median(dtVec);              % median inter-sample interval (ms)
fs = round(1000 / medianDt);
fsInterval = 1000 / fs;                % ms per sample

fprintf('=== PPG Peak Detection ===\n');
fprintf('File: %s\n', csvFile);
fprintf('Wavelength: %s | Samples: %d | Duration: %.1f s\n', wlName, N, N/fs);
fprintf('Auto-detected sampling rate: %d Hz (median dt = %.1f ms)\n', fs, medianDt);
fprintf('Signal range: [%.2f, %.2f]\n\n', min(rawSignal), max(rawSignal));

% Scale MIN_PEAK_INTERVAL to the actual sampling rate (~356 ms refractory)
MIN_PEAK_INTERVAL_SAMPLES = round(0.356 * fs);
fprintf('MIN_PEAK_INTERVAL_SAMPLES = %d (356 ms at %d Hz)\n', MIN_PEAK_INTERVAL_SAMPLES, fs);

t = (0:N-1)' / fs;         % time vector (seconds)

%% LP Filter coefficients (28-tap, from PPG.h)
B = [-0.002006653696, -0.005975075532, -0.003611062188,  0.01062607672,  0.01884616353, ...
     -0.0009668574203, -0.02431140281, -0.000889534771,  0.04532999545,  0.0189374499, ...
     -0.07443191856, -0.05996578187,   0.1688641608,     0.4258316755,   0.4258316755, ...
      0.1688641608,  -0.05996578187,  -0.07443191856,    0.0189374499,   0.04532999545, ...
     -0.000889534771, -0.02431140281, -0.0009668574203,  0.01884616353,  0.01062607672, ...
     -0.003611062188, -0.005975075532, -0.002006653696];
NB = length(B);

%% Apply LP filter or skip
if preFiltered
    fprintf('Pre-filtered mode: skipping LP filter.\n');
    filteredSignal = rawSignal;
    WARMUP = 2;
else
    fprintf('Applying %d-tap LP filter...\n', NB);
    lp_history = zeros(NB, 1);
    filteredSignal = zeros(N, 1);
    for n = 1:N
        lp_history(2:end) = lp_history(1:end-1);
        lp_history(1) = rawSignal(n);
        filteredSignal(n) = sum(B(:) .* lp_history(:));
    end
    WARMUP = NB;
end

%% Derivative statistics (skip warmup)
fullDeriv = [0; diff(filteredSignal)];
validDeriv = fullDeriv(WARMUP+1:end);
negDeriv = validDeriv(validDeriv < 0);

fprintf('\n--- Derivative Statistics (after %d-sample warmup) ---\n', WARMUP);
fprintf('  Min: %.4f | Max: %.4f | Std: %.4f\n', min(validDeriv), max(validDeriv), std(validDeriv));
if ~isempty(negDeriv)
    fprintf('  Neg percentiles: 5th=%.4f  25th=%.4f  50th=%.4f\n', ...
        prctile(negDeriv, 5), prctile(negDeriv, 25), prctile(negDeriv, 50));
end

if isempty(PPG_DER_THRESHOLD)
    minDeriv = min(validDeriv);
    PPG_DER_THRESHOLD = 0.30 * minDeriv;
    fprintf('  >> Auto-threshold = 30%% of min = %.4f\n', PPG_DER_THRESHOLD);
else
    fprintf('  >> Manual threshold: %.4f\n', PPG_DER_THRESHOLD);
end

crossings = sum(validDeriv <= PPG_DER_THRESHOLD);
fprintf('  >> Samples below threshold: %d (%.1f%%)\n\n', crossings, 100*crossings/length(validDeriv));

%% ==================== STATE MACHINE ====================
HISTORY_BUFFER_SIZE = max(1250, 5*fs);  % at least 5 seconds of history
filteredHistory   = zeros(HISTORY_BUFFER_SIZE, 1);
derivativeHistory = zeros(HISTORY_BUFFER_SIZE, 1);
timestampHistory  = zeros(HISTORY_BUFFER_SIZE, 1);
historyWriteIdx   = 1;

derivSignal  = zeros(N, 1);
clampedStore = zeros(N, 1);

INIT_PPG = 0;  SEARCH_PEAK_PPG = 1;  PEAK_CANDIDATE_PPG = 2;
procState = INIT_PPG;
numSamp = 0;

filtDeriv_cur  = 0;
filtDeriv_prev = 0;

candidatePulseWidth = 0;
currentMaxDiff      = 0;
indMaxDiff          = 0;
lastindMaxDiff      = 0;
currentMaxSlopeVal  = 0;
heartbeat           = false;
pulseStartVal       = 0;
lastPulseStartTime  = 0;

% Diagnostic counters
cnt_init_entry      = 0;
cnt_candidate_entry = 0;
cnt_candidate_short = 0;
cnt_candidate_close = 0;
cnt_candidate_ok    = 0;

% Output storage
pulseStarts = [];
pulseMids   = [];
pulseEnds   = [];
completedPulses = [];

for n = 1:N
    numSamp = numSamp + 1;
    timestamp_ms = numSamp * fsInterval;    % correct ms per sample at detected fs

    if numSamp < 2, continue; end

    rawDeriv = filteredSignal(n) - filteredSignal(n-1);
    derivSignal(n) = rawDeriv;

    filteredHistory(historyWriteIdx)   = filteredSignal(n);
    derivativeHistory(historyWriteIdx) = rawDeriv;
    timestampHistory(historyWriteIdx)  = timestamp_ms;
    historyWriteIdx = mod(historyWriteIdx, HISTORY_BUFFER_SIZE) + 1;

    filtDeriv_prev = filtDeriv_cur;
    if rawDeriv > 0
        filtDeriv_cur = 0;
    else
        filtDeriv_cur = rawDeriv;
    end
    clampedStore(n) = filtDeriv_cur;

    pulse_completed = false;

    switch procState
        case INIT_PPG
            if filtDeriv_cur <= PPG_DER_THRESHOLD && filtDeriv_prev > PPG_DER_THRESHOLD
                currentMaxDiff = filtDeriv_cur;
                indMaxDiff = numSamp;
                candidatePulseWidth = 1;
                currentMaxSlopeVal = filteredSignal(n);
                procState = PEAK_CANDIDATE_PPG;
                cnt_init_entry = cnt_init_entry + 1;
            end

        case SEARCH_PEAK_PPG
            if heartbeat && filtDeriv_cur >= 0 && filtDeriv_prev < 0
                pulseEndTime = timestamp_ms;
                pulseEnds(end+1, :) = [n, pulseEndTime, filteredSignal(n)];
                if ~isempty(completedPulses)
                    completedPulses(end).end_t    = pulseEndTime;
                    completedPulses(end).end_idx  = n;
                    completedPulses(end).width_ms = pulseEndTime - completedPulses(end).start_t;
                    completedPulses(end).height   = pulseStartVal;
                end
                heartbeat = false;
                pulse_completed = true;
            end

            if filtDeriv_cur <= PPG_DER_THRESHOLD && filtDeriv_prev >= PPG_DER_THRESHOLD
                indMaxDiff = numSamp;
                currentMaxDiff = filtDeriv_cur;
                currentMaxSlopeVal = filteredSignal(n);
                candidatePulseWidth = 1;
                procState = PEAK_CANDIDATE_PPG;
                cnt_candidate_entry = cnt_candidate_entry + 1;
            end

        case PEAK_CANDIDATE_PPG
            if filtDeriv_cur <= PPG_DER_THRESHOLD
                candidatePulseWidth = candidatePulseWidth + 1;
                if filtDeriv_cur <= currentMaxDiff
                    currentMaxDiff = filtDeriv_cur;
                    currentMaxSlopeVal = filteredSignal(n);
                    indMaxDiff = numSamp;
                end
            else
                if candidatePulseWidth >= MIN_CANDIDATE_WIDTH
                    timeSinceLastMaxDiff = indMaxDiff - lastindMaxDiff;
                    if timeSinceLastMaxDiff >= MIN_PEAK_INTERVAL_SAMPLES || lastindMaxDiff == 0
                        cnt_candidate_ok = cnt_candidate_ok + 1;

                        samplesAgoStart = 0;
                        startIndex = indMaxDiff;
                        for k = 0:(BACKWARD_SEARCH_RANGE - 1)
                            hIdx = mod(historyWriteIdx - k - 2, HISTORY_BUFFER_SIZE) + 1;
                            if derivativeHistory(hIdx) >= 0.0
                                samplesAgoStart = k;
                                startIndex = numSamp - k;
                                pulseStartVal = filteredHistory(hIdx);
                                break;
                            end
                        end

                        hIdxStart = mod(historyWriteIdx - samplesAgoStart - 2, HISTORY_BUFFER_SIZE) + 1;
                        pulseStartTime = timestampHistory(hIdxStart);
                        pulseStarts(end+1, :) = [startIndex, pulseStartTime, pulseStartVal];

                        rr_interval = 0;
                        bpm = 0;
                        if lastPulseStartTime ~= 0
                            rr_interval = pulseStartTime - lastPulseStartTime;
                            if rr_interval > 0
                                bpm = 60000 / rr_interval;
                            end
                        end
                        lastPulseStartTime = pulseStartTime;

                        samplesAgoMid = numSamp - indMaxDiff;
                        hIdxMid = mod(historyWriteIdx - samplesAgoMid - 2, HISTORY_BUFFER_SIZE) + 1;
                        pulseMidTime = timestampHistory(hIdxMid);
                        pulseMids(end+1, :) = [indMaxDiff, pulseMidTime, currentMaxSlopeVal];

                        lastindMaxDiff = indMaxDiff;
                        heartbeat = true;

                        newPulse.start_t   = pulseStartTime;
                        newPulse.mid_t     = pulseMidTime;
                        newPulse.end_t     = 0;
                        newPulse.width_ms  = 0;
                        newPulse.height    = 0;
                        newPulse.rr_ms     = rr_interval;
                        newPulse.bpm       = bpm;
                        newPulse.start_idx = startIndex;
                        newPulse.mid_idx   = indMaxDiff;
                        newPulse.end_idx   = 0;
                        completedPulses = [completedPulses; newPulse];
                    else
                        cnt_candidate_close = cnt_candidate_close + 1;
                    end
                else
                    cnt_candidate_short = cnt_candidate_short + 1;
                end
                procState = SEARCH_PEAK_PPG;
            end
    end
end

%% Diagnostics
nStarts = size(pulseStarts, 1);
nMids   = size(pulseMids, 1);
nEnds   = size(pulseEnds, 1);
nComplete = 0;
if ~isempty(completedPulses)
    nComplete = sum([completedPulses.end_t] > 0);
end

fprintf('--- State Machine Diagnostics ---\n');
fprintf('  INIT -> CANDIDATE entries:    %d\n', cnt_init_entry);
fprintf('  SEARCH -> CANDIDATE entries:  %d\n', cnt_candidate_entry);
fprintf('  Candidates rejected (width < %d): %d\n', MIN_CANDIDATE_WIDTH, cnt_candidate_short);
fprintf('  Candidates rejected (interval < %d): %d\n', MIN_PEAK_INTERVAL_SAMPLES, cnt_candidate_close);
fprintf('  Candidates CONFIRMED:         %d\n', cnt_candidate_ok);
fprintf('  Pulse ends detected:          %d\n', nEnds);
fprintf('  Completed pulses (start+end): %d\n\n', nComplete);

%% Feature table
if ~isempty(completedPulses)
    fprintf('===== Detected Pulses (%s @ %d Hz) =====\n', wlName, fs);
    fprintf('%-6s  %-12s  %-12s  %-12s  %-10s  %-12s  %-10s  %-8s\n', ...
        '#', 'Start(ms)', 'Mid(ms)', 'End(ms)', 'Width(ms)', 'Height', 'RR(ms)', 'BPM');
    fprintf('%s\n', repmat('-', 1, 95));
    for i = 1:length(completedPulses)
        p = completedPulses(i);
        fprintf('%-6d  %-12.1f  %-12.1f  %-12.1f  %-10.1f  %-12.2f  %-10.1f  %-8.1f\n', ...
            i, p.start_t, p.mid_t, p.end_t, p.width_ms, p.height, p.rr_ms, p.bpm);
    end
else
    fprintf('!! No pulses detected. Check diagnostics above.\n');
end

%% ========================= PLOTS =========================
figure('Name', sprintf('PPG Peak Detection - %s @ %dHz', wlName, fs), ...
       'Position', [50 50 1400 900]);

ax1 = subplot(4,1,1);
if preFiltered
    plot(t, rawSignal, 'b', 'LineWidth', 0.8);
    title(sprintf('Input Signal (%s) [pre-filtered, LP skipped]', wlName));
else
    yyaxis left;
    plot(t, rawSignal, 'Color', [0.7 0.7 0.7]);
    ylabel('Raw');
    yyaxis right;
    plot(t, filteredSignal, 'b', 'LineWidth', 0.8);
    ylabel('Filtered');
    title(sprintf('Raw (gray) vs LP-Filtered (blue) - %s', wlName));
end
grid on;

ax2 = subplot(4,1,2);
plot(t, filteredSignal, 'b', 'LineWidth', 0.8); hold on;
if ~isempty(pulseStarts)
    scatter(t(pulseStarts(:,1)), pulseStarts(:,3), 80, 'g', '^', 'filled', ...
        'DisplayName', sprintf('Pulse Start (%d)', nStarts));
end
if ~isempty(pulseMids)
    scatter(t(pulseMids(:,1)), pulseMids(:,3), 80, 'r', 'v', 'filled', ...
        'DisplayName', sprintf('Max Slope / Mid (%d)', nMids));
end
if ~isempty(pulseEnds)
    scatter(t(pulseEnds(:,1)), pulseEnds(:,3), 80, 'm', 's', 'filled', ...
        'DisplayName', sprintf('Pulse End (%d)', nEnds));
end
legend('Location', 'best');
title(sprintf('Filtered Signal with Landmarks (threshold=%.4f, fs=%dHz)', PPG_DER_THRESHOLD, fs));
ylabel('Amplitude'); grid on;

ax3 = subplot(4,1,3);
plot(t, derivSignal, 'b', 'LineWidth', 0.8); hold on;
yline(PPG_DER_THRESHOLD, 'k--', sprintf('Threshold (%.4f)', PPG_DER_THRESHOLD), ...
    'LineWidth', 1.5, 'LabelHorizontalAlignment', 'left');
if ~isempty(pulseMids)
    scatter(t(pulseMids(:,1)), derivSignal(pulseMids(:,1)), 80, 'r', 'v', 'filled');
end
title('Derivative of Filtered Signal');
ylabel('dY/dN'); grid on;

ax4 = subplot(4,1,4);
if ~isempty(completedPulses)
    rr_vals  = [completedPulses.rr_ms];
    bpm_vals = [completedPulses.bpm];
    valid = rr_vals > 0;
    if any(valid)
        midTimes = [completedPulses.mid_t] / 1000;
        yyaxis left;
        stem(midTimes(valid), rr_vals(valid), 'b', 'filled', 'MarkerSize', 4);
        ylabel('RR Interval (ms)');
        yyaxis right;
        plot(midTimes(valid), bpm_vals(valid), 'r-o', 'MarkerSize', 4, 'LineWidth', 1.2);
        ylabel('BPM');
        legend('RR Interval', 'BPM', 'Location', 'best');
    end
end
title('RR Intervals and Heart Rate');
xlabel('Time (s)'); grid on;

linkaxes([ax1 ax2 ax3], 'x');
xlim([t(1) t(end)]);
fprintf('\nDone. fs=%d Hz detected from CSV timestamps.\n', fs);
