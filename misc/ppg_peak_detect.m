%% ppg_peak_detect.m  –  1:1 replica of PPG::detectPeak() for em_10mm_along.csv
%
%  CSV contains filteredSample[0] captured at 100 Hz (already LP-filtered
%  on-device). No additional filtering is applied here.
%
%  Constants scaled from 250 Hz (C code) to 100 Hz (CSV):
%    MIN_PEAK_INTERVAL_SAMPLES:  89 @ 250 Hz  ->  36 @ 100 Hz  (~360 ms)
%    candidatePulseWidth >= 4 @ 250 Hz  ->  >= 2 @ 100 Hz  (~20 ms)
%    PPG_DER_THRESHOLD:          signal-dependent, tuned below

clear; clc; close all;

%% Read CSV  –  columns: [PPG Timestamp (ms), 950nm, 810nm, 670/770nm]
scriptDir = fileparts(mfilename('fullpath'));
data      = readtable(fullfile(scriptDir,'..','gateway_src','10mm_along','em_10mm_along.csv'));
signal    = data{:, 2};       % 950nm
N         = length(signal);

%% Constants (match PPG.cpp / PPG.h, scaled to 100 Hz)
fs                        = 100;
fsInterval                = 1000 / fs;           % 10 ms
PPG_DER_THRESHOLD         = -100;                % tuned for this data
MIN_PEAK_INTERVAL_SAMPLES = 36;                  % 89*(100/250) ≈ 36
HISTORY_BUFFER_SIZE       = 1000;                % same as C code
BACKWARD_SEARCH           = 50;                  % same as C code

%% Allocate  –  mirrors PPG class members
filtDerivative    = [0, 0];                      % [current, previous] (clamped)
filteredHistory   = zeros(HISTORY_BUFFER_SIZE,1);
derivativeHistory = zeros(HISTORY_BUFFER_SIZE,1);
historyTimestamps = zeros(HISTORY_BUFFER_SIZE,1);
historyWriteIndex = 0;                           % 0-indexed like C

INIT_PPG = 0;  SEARCH_PEAK_PPG = 1;  PEAK_CANDIDATE_PPG = 2;
procState           = INIT_PPG;
numSamp             = 0;
candidatePulseWidth = 0;
currentMaxDiff      = 0;
indMaxDiff          = 0;
lastindMaxDiff      = 0;
currentMaxSlopeVal  = 0;
heartbeat           = false;
pulseStartVal       = 0;
lastPulseStartTime  = 0;
numPulseStarts      = 0;
numPulseEnds        = 0;

%% Output arrays
derivStore = zeros(N,1);
pulseStarts = [];   % [sample, time_ms, value]
pulseMids   = [];
pulseEnds   = [];
features    = [];   % struct array

%% Main loop  –  each iteration = one call to update() + detectPeak()
%  signal(n) = filteredSample[0],  signal(n-1) = filteredSample[1]
for n = 1:N
    numSamp = numSamp + 1;
    timestamp = numSamp * fsInterval;

    % --- detectPeak() ---
    if numSamp < 2, continue; end

    % Compute derivative  (filtDerivative[1] = filtDerivative[0]; filtDerivative[0] = ...)
    filtDerivative(2) = filtDerivative(1);
    rawDeriv = signal(n) - signal(n-1);

    % Write to circular history BEFORE clamping
    idx = mod(historyWriteIndex, HISTORY_BUFFER_SIZE) + 1;   % 1-indexed MATLAB slot
    filteredHistory(idx)   = signal(n);
    derivativeHistory(idx) = rawDeriv;
    historyTimestamps(idx) = timestamp;
    historyWriteIndex      = historyWriteIndex + 1;          % keeps counting like C

    % Clamp positive derivatives to 0
    if rawDeriv > 0
        filtDerivative(1) = 0;
    else
        filtDerivative(1) = rawDeriv;
    end
    derivStore(n) = rawDeriv;

    pulse_completed = false;

    switch procState
        % ---- INIT_PPG ----
        case INIT_PPG
            if filtDerivative(1) <= PPG_DER_THRESHOLD && filtDerivative(2) > PPG_DER_THRESHOLD
                currentMaxDiff     = filtDerivative(1);
                indMaxDiff         = numSamp;
                candidatePulseWidth = 1;
                currentMaxSlopeVal = signal(n);
                procState = PEAK_CANDIDATE_PPG;
            end

        % ---- SEARCH_PEAK_PPG ----
        case SEARCH_PEAK_PPG
            % Detect Pulse End
            if heartbeat && filtDerivative(1) >= 0.0 && filtDerivative(2) < 0.0
                pulseEndTime = historyTimestamps(mod(historyWriteIndex - 1, HISTORY_BUFFER_SIZE) + 1);
                pulseEnds(end+1,:) = [n, pulseEndTime, signal(n)];
                numPulseEnds = numPulseEnds + 1;
                heartbeat = false;
                pulse_completed = true;

                if ~isempty(features)
                    features(end).end_t   = pulseEndTime;
                    features(end).end_idx = n;
                    features(end).width   = pulseEndTime - features(end).start_t;
                    features(end).height  = pulseStartVal;
                end
            end

            % Detect maximum slope crossing
            if filtDerivative(1) <= PPG_DER_THRESHOLD && filtDerivative(2) >= PPG_DER_THRESHOLD
                indMaxDiff          = numSamp;
                currentMaxDiff      = filtDerivative(1);
                currentMaxSlopeVal  = signal(n);
                candidatePulseWidth = 1;
                procState = PEAK_CANDIDATE_PPG;
            end

        % ---- PEAK_CANDIDATE_PPG ----
        case PEAK_CANDIDATE_PPG
            if filtDerivative(1) <= PPG_DER_THRESHOLD
                candidatePulseWidth = candidatePulseWidth + 1;
                if filtDerivative(1) <= currentMaxDiff
                    currentMaxDiff     = filtDerivative(1);
                    currentMaxSlopeVal = signal(n);
                    indMaxDiff         = numSamp;
                end
            else
                if candidatePulseWidth >= 2       % 4 @ 250Hz -> 2 @ 100Hz
                    timeSinceLast = indMaxDiff - lastindMaxDiff;
                    if timeSinceLast >= MIN_PEAK_INTERVAL_SAMPLES || lastindMaxDiff == 0

                        % Backward search for pulse start (derivative >= 0)
                        samplesAgoStart = 0;
                        startIndex      = indMaxDiff;
                        for k = 0:BACKWARD_SEARCH-1
                            hIdx = mod(historyWriteIndex - k - 1, HISTORY_BUFFER_SIZE) + 1;
                            if derivativeHistory(hIdx) >= 0.0
                                samplesAgoStart = k;
                                startIndex = numSamp - k;
                                pulseStartVal = filteredHistory(hIdx);
                                break;
                            end
                        end

                        % Pulse start time
                        hS = mod(historyWriteIndex - samplesAgoStart - 1, HISTORY_BUFFER_SIZE) + 1;
                        pulseStartTime = historyTimestamps(hS);
                        pulseStarts(end+1,:) = [startIndex, pulseStartTime, pulseStartVal];
                        numPulseStarts = numPulseStarts + 1;

                        % RR interval
                        rr = 0; bpm = 0;
                        if lastPulseStartTime ~= 0
                            rr = pulseStartTime - lastPulseStartTime;
                            if rr > 0, bpm = 60000 / rr; end
                        end
                        lastPulseStartTime = pulseStartTime;

                        % Pulse mid time (timestamp at max slope)
                        samplesAgoMid = numSamp - indMaxDiff;
                        hM = mod(historyWriteIndex - samplesAgoMid - 1, HISTORY_BUFFER_SIZE) + 1;
                        pulseMidTime = historyTimestamps(hM);
                        pulseMids(end+1,:) = [indMaxDiff, pulseMidTime, currentMaxSlopeVal];

                        lastindMaxDiff = indMaxDiff;
                        heartbeat = true;

                        f.start_t   = pulseStartTime;
                        f.mid_t     = pulseMidTime;
                        f.end_t     = 0;
                        f.start_idx = startIndex;
                        f.mid_idx   = indMaxDiff;
                        f.end_idx   = 0;
                        f.width     = 0;
                        f.height    = 0;
                        f.rr        = rr;
                        f.bpm       = bpm;
                        features = [features; f];
                    end
                end
                procState = SEARCH_PEAK_PPG;
            end
    end
end

%% Print results
nP = length(features);
fprintf('Detected %d pulses (%d completed)\n\n', nP, sum([features.end_t]>0));
if nP > 0
    fprintf('%-5s %-10s %-10s %-10s %-10s %-10s %-10s %-10s %-8s %-8s\n',...
        '#','StartSamp','MidSamp','EndSamp','Start(ms)','Mid(ms)','End(ms)','Width(ms)','RR(ms)','BPM');
    fprintf('%s\n', repmat('-',1,92));
    for i = 1:nP
        fprintf('%-5d %-10d %-10d %-10d %-10.0f %-10.0f %-10.0f %-10.0f %-8.0f %-8.1f\n',...
            i, features(i).start_idx, features(i).mid_idx, features(i).end_idx,...
            features(i).start_t, features(i).mid_t, features(i).end_t,...
            features(i).width, features(i).rr, features(i).bpm);
    end
end

%% Plots
s = (1:N)';
figure();

ax1 = subplot(3,1,1);
plot(s, signal, 'b'); hold on;
if ~isempty(pulseStarts), scatter(pulseStarts(:,1), pulseStarts(:,3), 60,'g','^','filled'); end
if ~isempty(pulseMids),   scatter(pulseMids(:,1),   pulseMids(:,3),   60,'r','v','filled'); end
if ~isempty(pulseEnds),   scatter(pulseEnds(:,1),   pulseEnds(:,3),   60,'m','s','filled'); end
legend('Signal','Start','Mid','End','Location','best');
title('950nm with pulse landmarks'); ylabel('Amplitude'); xlabel('Sample'); grid on;

ax2 = subplot(3,1,2);
plot(s, derivStore, 'b'); hold on;
yline(PPG_DER_THRESHOLD, 'k--', 'LineWidth',1.5);
if ~isempty(pulseMids), scatter(pulseMids(:,1), derivStore(pulseMids(:,1)), 60,'r','v','filled'); end
title('Derivative'); ylabel('dY/dN'); xlabel('Sample'); grid on;

ax3 = subplot(3,1,3);
if nP > 0
    rr = [features.rr]; bp = [features.bpm]; v = rr > 0; mi = [features.mid_idx];
    if any(v)
        yyaxis left;  stem(mi(v), rr(v), 'b','filled','MarkerSize',4); ylabel('RR (ms)');
        yyaxis right; plot(mi(v), bp(v), 'r-o','MarkerSize',4,'LineWidth',1.2); ylabel('BPM');
        legend('RR','BPM','Location','best');
    end
end
title('RR interval / BPM'); xlabel('Sample'); grid on;

linkaxes([ax1 ax2],'x'); xlim([1 N]);
