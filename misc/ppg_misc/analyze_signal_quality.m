%% Signal Quality Analysis - PPG Sensor Configurations
% Compares 10mm_side, 10mm_along, 19mm_side, 19mm_along
% Data is already filtered. Compare signal amplitudes directly.
clear; clc; close all;

%% Setup
dataRoot = fullfile(fileparts(mfilename('fullpath')), '..', ...
    'gateway_src', 'experimentation_data');
configs = {'10mm_side', '10mm_along', '19mm_side', '19mm_along'};
wavelengths = {'950nm', '810nm', '670/770nm'};
wlCols = [2, 3, 4];
fs = 100; % Hz

results = struct();

%% Process each configuration
for ci = 1:length(configs)
    config = configs{ci};
    folder = fullfile(dataRoot, config);
    if ~isfolder(folder)
        fprintf('[SKIP] %s not found\n', folder);
        continue;
    end
    
    csvFiles = dir(fullfile(folder, '*.csv'));
    fprintf('\n%s\n', repmat('=', 1, 60));
    fprintf('Configuration: %s  (%d files)\n', config, length(csvFiles));
    fprintf('%s\n', repmat('=', 1, 60));
    
    for fi = 1:length(csvFiles)
        filepath = fullfile(folder, csvFiles(fi).name);
        subject = extractBefore(csvFiles(fi).name, '_');
        
        data = readtable(filepath, 'VariableNamingRule', 'preserve');
        nSamples = height(data);
        duration = nSamples / fs;
        
        fprintf('\n  Subject: %s  (%d samples, %.1fs)\n', subject, nSamples, duration);
        
        for wi = 1:length(wavelengths)
            wl = wavelengths{wi};
            if (strcmp(config, '19mm_along') || strcmp(config, '19mm_side')) && wi == 3
                continue;
            end
            sig = data{:, wlCols(wi)};
            
            if length(sig) < fs * 2
                fprintf('    %s: too short, skipped\n', wl);
                continue;
            end
            
            m = computeMetrics(sig, fs);
            
            cfgField = strrep(config, 'mm_', 'mm');
            wlField = strrep(strrep(wl, '/', '_'), 'nm', '');
            rKey = sprintf('cfg_%s_%s', cfgField, wlField);
            if ~isfield(results, rKey)
                results.(rKey) = [];
            end
            results.(rKey) = [results.(rKey); m];
            
            fprintf('    %s: Mean=%.1f  PP=%.1f  Std=%.1f  Peaks=%d  HR=%.1f+/-%.1fbpm  HRvalid=%.0f%%\n', ...
                wl, m.mean_amp, m.pp_amplitude, m.std_amp, m.n_peaks, ...
                m.hr_mean, m.hr_std, m.hr_valid_pct);
        end
    end
end

%% Summary Table
fprintf('\n\n%s\n', repmat('=', 1, 110));
fprintf('SUMMARY: Mean +/- Std across all subjects\n');
fprintf('%s\n', repmat('=', 1, 110));
fprintf('%-14s %-12s %-16s %-16s %-16s %-14s %-14s %s\n', ...
    'Config', 'Wavelength', 'Mean Amp', 'PP Amp', 'Std (AC)', 'HR valid%', 'HR (bpm)', 'N');
fprintf('%s\n', repmat('-', 1, 110));

summaryData = struct();

for ci = 1:length(configs)
    config = configs{ci};
    cfgField = strrep(config, 'mm_', 'mm');
    
    for wi = 1:length(wavelengths)
        wl = wavelengths{wi};
        wlField = strrep(strrep(wl, '/', '_'), 'nm', '');
        rKey = sprintf('cfg_%s_%s', cfgField, wlField);
        
        if ~isfield(results, rKey) || isempty(results.(rKey))
            continue;
        end
        
        d = results.(rKey);
        n = length(d);
        
        summaryData.(rKey).mean_amp = [mean([d.mean_amp]), std([d.mean_amp])];
        summaryData.(rKey).pp = [mean([d.pp_amplitude]), std([d.pp_amplitude])];
        summaryData.(rKey).std_amp = [mean([d.std_amp]), std([d.std_amp])];
        summaryData.(rKey).hr_valid = [mean([d.hr_valid_pct]), std([d.hr_valid_pct])];
        summaryData.(rKey).hr_mean = [mean([d.hr_mean]), std([d.hr_mean])];
        summaryData.(rKey).n = n;
        
        fprintf('%-14s %-12s %8.1f+/-%-6.1f %8.1f+/-%-6.1f %8.1f+/-%-6.1f %5.1f+/-%-5.1f %5.1f+/-%-5.1f %d\n', ...
            config, wl, ...
            summaryData.(rKey).mean_amp(1), summaryData.(rKey).mean_amp(2), ...
            summaryData.(rKey).pp(1), summaryData.(rKey).pp(2), ...
            summaryData.(rKey).std_amp(1), summaryData.(rKey).std_amp(2), ...
            summaryData.(rKey).hr_valid(1), summaryData.(rKey).hr_valid(2), ...
            summaryData.(rKey).hr_mean(1), summaryData.(rKey).hr_mean(2), n);
    end
end

%% Rankings
fprintf('\n%s\n', repmat('=', 1, 80));
fprintf('RANKING by Peak-to-Peak Amplitude (mean across wavelengths)\n');
fprintf('%s\n', repmat('=', 1, 80));

scores = zeros(length(configs), 1);
for ci = 1:length(configs)
    cfgField = strrep(configs{ci}, 'mm_', 'mm');
    vals = [];
    for wi = 1:length(wavelengths)
        wlField = strrep(strrep(wavelengths{wi}, '/', '_'), 'nm', '');
        rKey = sprintf('cfg_%s_%s', cfgField, wlField);
        if isfield(summaryData, rKey)
            vals = [vals, summaryData.(rKey).pp(1)];
        end
    end
    if ~isempty(vals); scores(ci) = mean(vals); end
end
[~, idx] = sort(scores, 'descend');
for rank = 1:length(idx)
    fprintf('  %d. %-14s  avg PP amplitude = %.1f\n', rank, configs{idx(rank)}, scores(idx(rank)));
end

fprintf('\n%s\n', repmat('=', 1, 80));
fprintf('RANKING by HR Detection Validity (mean across wavelengths)\n');
fprintf('%s\n', repmat('=', 1, 80));

scores2 = zeros(length(configs), 1);
for ci = 1:length(configs)
    cfgField = strrep(configs{ci}, 'mm_', 'mm');
    vals = [];
    for wi = 1:length(wavelengths)
        wlField = strrep(strrep(wavelengths{wi}, '/', '_'), 'nm', '');
        rKey = sprintf('cfg_%s_%s', cfgField, wlField);
        if isfield(summaryData, rKey)
            vals = [vals, summaryData.(rKey).hr_valid(1)];
        end
    end
    if ~isempty(vals); scores2(ci) = mean(vals); end
end
[~, idx2] = sort(scores2, 'descend');
for rank = 1:length(idx2)
    fprintf('  %d. %-14s  avg HR validity = %.1f%%\n', rank, configs{idx2(rank)}, scores2(idx2(rank)));
end

%% Plot 1: Amplitude comparison bar charts
figure('Name', 'Signal Amplitude Comparison', 'Position', [100 100 1200 500]);

plotMetrics = {'mean_amp', 'pp', 'std_amp'};
plotTitles = {'Mean Signal Amplitude', 'Peak-to-Peak Amplitude', 'Signal Std Dev (AC component)'};

for pi = 1:3
    subplot(1, 3, pi);
    means = zeros(length(configs), length(wavelengths));
    errs = zeros(length(configs), length(wavelengths));
    
    for ci = 1:length(configs)
        cfgField = strrep(configs{ci}, 'mm_', 'mm');
        for wi = 1:length(wavelengths)
            wlField = strrep(strrep(wavelengths{wi}, '/', '_'), 'nm', '');
            rKey = sprintf('cfg_%s_%s', cfgField, wlField);
            if isfield(summaryData, rKey)
                v = summaryData.(rKey).(plotMetrics{pi});
                means(ci, wi) = v(1);
                errs(ci, wi) = v(2);
            end
        end
    end
    
    b = bar(means);
    hold on;
    nGroups = size(means, 1);
    nBars = size(means, 2);
    groupWidth = min(0.8, nBars/(nBars + 1.5));
    for bi = 1:nBars
        x = (1:nGroups) - groupWidth/2 + (2*bi-1) * groupWidth / (2*nBars);
        errorbar(x, means(:,bi), errs(:,bi), 'k', 'LineStyle', 'none', 'LineWidth', 1);
    end
    hold off;
    
    set(gca, 'XTickLabel', strrep(configs, '_', ' '));
    title(plotTitles{pi});
    legend(wavelengths, 'Location', 'best');
    grid on;
end

sgtitle('PPG Signal Amplitude: Sensor Configuration Comparison');

%% Plot 2: Example waveforms (one subject per config, 5 seconds)
figure('Name', 'Example Waveforms', 'Position', [100 100 1400 900]);

for ci = 1:length(configs)
    config = configs{ci};
    folder = fullfile(dataRoot, config);
    csvFiles = dir(fullfile(folder, '*.csv'));
    
    filepath = fullfile(folder, csvFiles(1).name);
    subject = extractBefore(csvFiles(1).name, '_');
    data = readtable(filepath, 'VariableNamingRule', 'preserve');
    
    nShow = min(500, height(data));
    t = (0:nShow-1) / fs;
    
    for wi = 1:3
        subplot(4, 3, (ci-1)*3 + wi);
        sig = data{1:nShow, wlCols(wi)};
        plot(t, sig, 'b', 'LineWidth', 0.8);
        
        if wi == 1
            ylabel(strrep(config, '_', ' '), 'FontWeight', 'bold');
        end
        if ci == 1
            title(wavelengths{wi});
        end
        if ci == 4
            xlabel('Time (s)');
        end
        grid on;
        xlim([0 t(end)]);
    end
end

sgtitle(sprintf('Example Waveforms (%s)', subject));

fprintf('\nDone. Figures generated.\n');

%% ======================== Helper Functions ========================

function m = computeMetrics(sig, fs)
    m.mean_amp = mean(sig);
    m.std_amp = std(sig);
    m.pp_amplitude = prctile(sig, 97.5) - prctile(sig, 2.5);
    m.min_val = min(sig);
    m.max_val = max(sig);
    
    % Peak detection on the raw signal
    [~, locs] = findpeaks(sig, 'MinPeakDistance', round(fs * 0.4), ...
        'MinPeakProminence', m.std_amp * 0.3);
    m.n_peaks = length(locs);
    
    m.hr_mean = 0;
    m.hr_std = 0;
    m.hr_valid_pct = 0;
    if length(locs) > 2
        intervals = diff(locs) / fs;
        hrs = 60 ./ intervals;
        valid = hrs >= 40 & hrs <= 200;
        m.hr_valid_pct = sum(valid) / length(hrs) * 100;
        if sum(valid) > 0
            m.hr_mean = mean(hrs(valid));
            m.hr_std = std(hrs(valid));
        end
    end
    
    m.duration_s = length(sig) / fs;
end
