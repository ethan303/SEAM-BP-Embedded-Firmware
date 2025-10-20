clc; clear; close all;

%% PATH AND INPUT DATASET
path = 'C:\Users\ebug4\Downloads\ptb-xl\ptb-xl';  
cd(path);

% Sampling rate of the ECG signal (Hz)
sampling_rate = 500;

% Read CSV database metadata
database = readtable(fullfile(path, 'ptbxl_database.csv'));

% Convert SCP codes to JSON struct
scp_str = database.scp_codes{1};
scp_str = strrep(scp_str, '''', '"');  
database.scp_codes{1} = jsondecode(scp_str);

% Load ECG record
if sampling_rate == 100
    filename = database.filename_lr{1};
else
    filename = database.filename_hr{1};
end
record_name = strrep(filename, '/', filesep);

% Read ECG signal from WFDB record
[ecg1, Fs, tm] = rdsamp(record_name);  % ecg1 = ECG data
num_leads = 3;  % Process first 3 leads only

samples = 1:length(ecg1(:,1));

% Pre/post window for heartbeat extraction
pre_ms  = 300;
post_ms = 300;

%% -------------------- Streaming ECG Processing --------------------
for lead = 1:num_leads
    ecg = ecg1(:,lead);

    [heartbeat_windows, r_peaks] = streaming_ecg_windows(ecg, Fs, pre_ms, post_ms);

    fprintf('Lead %d Average Heart Rate: %.2f BPM\n', lead, mean(60 ./ diff(r_peaks/Fs)));
    fprintf('Extracted %d heartbeat windows for Lead %d\n', length(heartbeat_windows), lead);
end

%% -------------------- STREAMING FUNCTION --------------------
function [heartbeat_windows, r_peaks] = streaming_ecg_windows(ecg_signal, Fs, pre_ms, post_ms)
% STREAMING_ECG_WINDOWS
% Process ECG signal in streaming manner and extract heartbeat windows aligned at R-peaks.
%
% Inputs:
%   ecg_signal - raw ECG (1D vector)
%   Fs         - sampling rate (Hz)
%   pre_ms     - ms before R-peak to include
%   post_ms    - ms after R-peak to include
%
% Outputs:
%   heartbeat_windows - cell array of heartbeat windows (structs with signal, time, R_index, R_value)
%   r_peaks          - indices of detected R-peaks

    pre_samples  = round(pre_ms * Fs / 1000);
    post_samples = round(post_ms * Fs / 1000);
    N = length(ecg_signal);
    
    min_rr_sec = 0.25;              % Minimum RR interval to avoid double-counting
    min_distance = round(min_rr_sec * Fs);
    
    % Buffers
    circ_buf = [];  % circular buffer of filtered samples
    sq_buf   = [];  % squared derivative buffer
    mwi_buf  = [];  % moving window integration buffer
    
    heartbeat_windows = {};
    r_peaks = [];
    last_r_idx = -Inf;
    win_count = 1;
    
    mwi_window_ms = 100;  % Moving window integration size
    
    for n = 1:N
        % -----------------------------
        % 1. Bandpass filter (incremental)
        % -----------------------------
        circ_buf = [circ_buf; ecg_signal(n)];
        ecg_bp = bandpass_filt(circ_buf, Fs, 0.5, 40, 101);  % use existing function
        bp_sample = ecg_bp(end);
        
        % -----------------------------
        % 2. Derivative
        % -----------------------------
        if length(circ_buf) >= 5
            ecg_der = derivative_filt(ecg_bp, Fs);
            der_sample = ecg_der(end);
        else
            der_sample = 0;
        end
        
        % -----------------------------
        % 3. Squaring
        % -----------------------------
        sq_sample = der_sample^2;
        sq_buf = [sq_buf; sq_sample];
        
        % -----------------------------
        % 4. Moving Window Integration
        % -----------------------------
        mwi_buf = moving_window_integration(sq_buf, Fs, mwi_window_ms);
        mwi_sample = mwi_buf(end);
        
        % -----------------------------
        % 5. QRS detection
        % -----------------------------
        % Only detect if enough samples for min_distance
        if length(mwi_buf) >= min_distance
            % Apply your existing adaptive threshold detection on the last min_distance samples
            start_idx = length(mwi_buf) - min_distance + 1;
            [qrs_i, qrs_amp] = detect_qrs(mwi_buf(start_idx:end), Fs, 0.2);
            
            if ~isempty(qrs_i)
                % Adjust index to absolute sample
                candidate_idx = n - min_distance + qrs_i(end);
                
                % Check refractory period
                if (candidate_idx - last_r_idx) >= min_distance
                    r_idx = candidate_idx;
                    r_peaks(end+1) = r_idx;
                    
                    % Extract heartbeat window
                    start_win = max(r_idx - pre_samples, 1);
                    end_win   = min(r_idx + post_samples, N);
                    hb_signal = ecg_signal(start_win:end_win);
                    t_axis    = (- (r_idx - start_win) : (end_win - r_idx)) / Fs;
                    
                    heartbeat_windows{win_count} = struct(...
                        'signal', hb_signal, ...
                        'time', t_axis, ...
                        'R_index', r_idx, ...
                        'R_value', ecg_signal(r_idx) ...
                    );
                    win_count = win_count + 1;
                    last_r_idx = r_idx;
                end
            end
        end
    end
    
    fprintf('Extracted %d heartbeat windows\n', length(heartbeat_windows));
    
    % Optional plot
    figure; hold on;
    title('Heartbeat Windows (Aligned at R-peak)');
    xlabel('Time (s)'); ylabel('ECG (mV)');
    for k = 1:length(heartbeat_windows)
        plot(heartbeat_windows{k}.time, heartbeat_windows{k}.signal);
    end
    grid on;
end


%% -------------------- EXISTING FUNCTIONS --------------------
function y = bandpass_filt(x, fs, fc_low, fc_high, N)
x = x - mean(x);
n = 0:N-1;
middle = (N-1)/2;
x_idx = n - middle;
w = 0.54 - 0.46*cos(2*pi*n/(N-1));
h_lp_low = zeros(1,N);
for k = 1:N
    if x_idx(k)==0
        h_lp_low(k) = 2*fc_low/fs;
    else
        h_lp_low(k) = sin(2*pi*fc_low/fs*x_idx(k))/(pi*x_idx(k));
    end
end
h_lp_low = h_lp_low.*w; h_lp_low = h_lp_low/sum(h_lp_low);
h_hp = zeros(1,N); h_hp((N+1)/2)=1; h_hp=h_hp-h_lp_low;
h_lp_high = zeros(1,N);
for k=1:N
    if x_idx(k)==0
        h_lp_high(k) = 2*fc_high/fs;
    else
        h_lp_high(k) = sin(2*pi*fc_high/fs*x_idx(k))/(pi*x_idx(k));
    end
end
h_lp_high=h_lp_high.*w; h_lp_high=h_lp_high/sum(h_lp_high);
ecg_hp = conv(x,h_hp,'same');
y = conv(ecg_hp,h_lp_high,'same');
y = y - mean(y);
end

function y = derivative_filt(x, fs)
T=1/fs; y=zeros(size(x));
for n=3:length(x)-2
    y(n) = (-x(n-2)-2*x(n-1)+2*x(n+1)+x(n+2))/(8*T);
end
y = y/max(abs(y));
end

function y = moving_window_integration(x, fs, window_ms)
window_samples = round(window_ms*fs/1000);
y = conv(x, ones(1,window_samples)/window_samples, 'same');
end

function [qrs_i, qrs_amp] = detect_qrs(x, fs, min_dist_sec)
min_distance = round(min_dist_sec*fs);
x_norm = x/max(x);
qrs_i = []; qrs_amp = [];
i=1;
while i<=length(x_norm)
    window_end = min(i+round(0.5*fs),length(x_norm));
    local_window = x_norm(i:window_end);
    threshold = 0.25 + 0.5*mean(local_window);
    if x_norm(i)>threshold
        search_start=max(i-min_distance,1);
        search_end=min(i+min_distance,length(x_norm));
        [peak_val, peak_idx] = max(x_norm(search_start:search_end));
        peak_idx = peak_idx + search_start -1;
        qrs_i = [qrs_i peak_idx];
        qrs_amp = [qrs_amp peak_val];
        i = peak_idx + round(min_distance*0.8);
    else
        i=i+1;
    end
end
end
