% MATLAB script to plot and visualize PPG processing results
% Generated from test_PPG_EM.c output
%
% Usage: plot_PPG_EM
% Make sure ppg_processed_results.csv and ppg_peaks.csv are in the same directory

clear all;
close all;
clc;

% File names
resultsFile = 'ppg_processed_results.csv';
peaksFile = 'ppg_peaks.csv';

% Check if files exist
if ~exist(resultsFile, 'file')
    error('Error: %s not found. Please run test_PPG_EM.c first.', resultsFile);
end

if ~exist(peaksFile, 'file')
    warning('Warning: %s not found. Peak markers will not be displayed.', peaksFile);
    hasPeaks = false;
else
    hasPeaks = true;
end

fprintf('Loading processed PPG data...\n');

% Read processed results
data = readtable(resultsFile);
sample = data.Sample;
timestamp = data.Timestamp_ms;
rawValue = data.Raw_Value;
hpfOutput = data.HPF_Output;
filteredOutput = data.Filtered_Output;
derivative = data.Derivative;
% Check if SecondDerivative column exists
if ismember('SecondDerivative', data.Properties.VariableNames)
    secondDerivative = data.SecondDerivative;
    hasSecondDerivative = true;
else
    secondDerivative = [];
    hasSecondDerivative = false;
    warning('SecondDerivative column not found in CSV.');
end
peakDetected = data.Peak_Detected;

% Check if ZeroCrossing_Detected column exists (for backward compatibility)
if ismember('ZeroCrossing_Detected', data.Properties.VariableNames)
    zeroCrossingDetected = data.ZeroCrossing_Detected;
    % Extract zero crossing samples from C program output
    zeroCrossingSamples = sample(zeroCrossingDetected == 1);
    fprintf('Found %d zero crossings from C program output\n', length(zeroCrossingSamples));
else
    zeroCrossingSamples = [];
    warning('ZeroCrossing_Detected column not found in CSV. Zero crossings will not be displayed.');
end

% Check if DicroticNotch_Detected column exists
if ismember('DicroticNotch_Detected', data.Properties.VariableNames)
    dicroticNotchDetected = data.DicroticNotch_Detected;
    % Extract dicrotic notch samples from C program output
    dicroticNotchSamples = sample(dicroticNotchDetected == 1);
    fprintf('Found %d dicrotic notches from C program output\n', length(dicroticNotchSamples));
else
    dicroticNotchSamples = [];
    warning('DicroticNotch_Detected column not found in CSV. Dicrotic notches will not be displayed.');
end

% Check if DicroticNotch_Detected column exists
if ismember('DicroticNotch_Detected', data.Properties.VariableNames)
    dicroticNotchDetected = data.DicroticNotch_Detected;
    % Extract dicrotic notch samples from C program output
    dicroticNotchSamples = sample(dicroticNotchDetected == 1);
    fprintf('Found %d dicrotic notches from C program output\n', length(dicroticNotchSamples));
else
    dicroticNotchSamples = [];
    warning('DicroticNotch_Detected column not found in CSV. Dicrotic notches will not be displayed.');
end

% Read peak information if available
if hasPeaks
    peaks = readtable(peaksFile);
    peakSamples = peaks.Sample_Number;
    peakValues = peaks.Peak_Value;
    % Check for old or new column name
    if ismember('Timestamp_ms', peaks.Properties.VariableNames)
        peakTimestamps = peaks.Timestamp_ms;
    elseif ismember('TimeOfPeak_ms', peaks.Properties.VariableNames)
        peakTimestamps = peaks.TimeOfPeak_ms;
    else
        % Calculate from sample number if time column not available
        peakTimestamps = peakSamples * (1000 / 250);  % Assuming 250 Hz sampling rate
    end
    % Check for MaxSlope_Value column (new format) or MaxSlope_Value (old format)
    if ismember('MaxSlope_Value', peaks.Properties.VariableNames)
        maxSlopeValues = peaks.MaxSlope_Value;  % Maximum derivative values at peaks
    else
        maxSlopeValues = zeros(height(peaks), 1);  % Default if not available
    end
    % ZeroCrossing_BeforePeak may not exist in new format
    if ismember('ZeroCrossing_BeforePeak', peaks.Properties.VariableNames)
        zeroCrossingBeforePeak = peaks.ZeroCrossing_BeforePeak;  % Zero crossings before peaks
    else
        zeroCrossingBeforePeak = zeros(height(peaks), 1);  % Default if not available
    end
    fprintf('Found %d detected peaks\n', height(peaks));
end

% Zero crossings are now read from C program output (ZeroCrossing_Detected column)
% No need to detect them independently in MATLAB

fprintf('Plotting results...\n');

% Create figure with four subplots (or three if no second derivative)
if hasSecondDerivative
    numSubplots = 4;
else
    numSubplots = 3;
end
figure;
movegui('center');  % Center the figure on the screen

% Plot 1: Raw Signal
subplot(numSubplots, 1, 1);
plot(sample(200:end), rawValue(200:end), 'b-', 'LineWidth', 1.5);
xlabel('Sample Number');
ylabel('Amplitude');
title('Raw PPG Signal');
grid on;
axis tight;

% Plot 2: Filtered Signal with Peaks and Max Slopes
subplot(numSubplots, 1, 2);
plot(sample(200:end), filteredOutput(200:end), 'r-', 'LineWidth', 1.5);
hold on;
legendEntries = {'Filtered Signal'};
if hasPeaks
    % Mark peaks (at locations of maximum negative slopes)
    scatter(peakSamples(2:end), peakValues(2:end), 20, 'ko', 'filled', 'MarkerEdgeColor', 'k', 'LineWidth', 1);
    legendEntries{end+1} = 'Max Slopes';
end
% Mark zero crossings on filtered signal
if ~isempty(zeroCrossingSamples)
    zeroCrossingValues = interp1(sample(200:end), filteredOutput(200:end), zeroCrossingSamples, 'linear');
    scatter(zeroCrossingSamples, zeroCrossingValues, 50, 'g^', 'filled', 'MarkerEdgeColor', 'g', 'LineWidth', 1);
    legendEntries{end+1} = 'Detected Peaks';
end
% Mark dicrotic notches on filtered signal
if ~isempty(dicroticNotchSamples)
    dicroticNotchValues = interp1(sample(200:end), filteredOutput(200:end), dicroticNotchSamples, 'linear');
    scatter(dicroticNotchSamples, dicroticNotchValues, 60, 'bv', 'filled', 'MarkerEdgeColor', 'b', 'LineWidth', 1);
    legendEntries{end+1} = 'Dicrotic Notches';
end
if length(legendEntries) > 1
    legend(legendEntries, 'Location', 'best');
end
xlabel('Sample Number');
ylabel('Amplitude');
title('Filtered PPG Signal with Detected Peaks');
grid on;
axis tight;
hold off;

% Plot 3: First Derivative
subplot(numSubplots, 1, 3);
plot(sample(200:end), derivative(200:end), 'm-', 'LineWidth', 1.5);
hold on;
yline(0, 'k-', 'Zero Line', 'LineWidth', 0.5);  % Zero line for reference
yline(-100, 'r--', 'Threshold (-100)', 'LineWidth', 1.5);
legendEntries = {'First Derivative', 'Zero Line', 'Threshold'};
if hasPeaks
    % Mark maximum derivatives (most negative slopes) at peak locations
    scatter(peakSamples(2:end), maxSlopeValues(2:end), 100, 'ko', 'filled', 'MarkerEdgeColor', 'k', 'LineWidth', 2);
    legendEntries{end+1} = 'Max Derivatives';
end
% Mark zero crossings on derivative plot
if ~isempty(zeroCrossingSamples)
    zeroCrossingDerivValues = interp1(sample(200:end), derivative(200:end), zeroCrossingSamples, 'linear');
    scatter(zeroCrossingSamples, zeroCrossingDerivValues, 50, 'g^', 'filled', 'MarkerEdgeColor', 'g', 'LineWidth', 1);
    legendEntries{end+1} = 'Zero Crossings';
end
% Mark dicrotic notches on derivative plot
if ~isempty(dicroticNotchSamples)
    dicroticNotchDerivValues = interp1(sample(200:end), derivative(200:end), dicroticNotchSamples, 'linear');
    scatter(dicroticNotchSamples, dicroticNotchDerivValues, 60, 'bv', 'filled', 'MarkerEdgeColor', 'b', 'LineWidth', 1);
    legendEntries{end+1} = 'Dicrotic Notches';
end
legend(legendEntries, 'Location', 'best');
xlabel('Sample Number');
ylabel('First Derivative');
title('First Derivative (for Peak Detection)');
grid on;
axis tight;
hold off;

% Plot 4: Second Derivative (if available)
if hasSecondDerivative
    subplot(numSubplots, 1, 4);
    plot(sample(200:end), secondDerivative(200:end), 'c-', 'LineWidth', 1.5);
    hold on;
    yline(0, 'k-', 'Zero Line', 'LineWidth', 0.5);  % Zero line for reference
    legendEntries = {'Second Derivative', 'Zero Line'};
    if hasPeaks
        % Mark second derivative values at peak locations
        secondDerivAtPeaks = interp1(sample(200:end), secondDerivative(200:end), peakSamples(2:end), 'linear');
        scatter(peakSamples(2:end), secondDerivAtPeaks, 100, 'ko', 'filled', 'MarkerEdgeColor', 'k', 'LineWidth', 2);
        legendEntries{end+1} = 'At Peaks';
    end
    % Mark zero crossings on second derivative plot
    if ~isempty(zeroCrossingSamples)
        zeroCrossingSecondDerivValues = interp1(sample(200:end), secondDerivative(200:end), zeroCrossingSamples, 'linear');
        scatter(zeroCrossingSamples, zeroCrossingSecondDerivValues, 50, 'g^', 'filled', 'MarkerEdgeColor', 'g', 'LineWidth', 1);
        legendEntries{end+1} = 'Zero Crossings';
    end
    % Mark dicrotic notches on second derivative plot
    if ~isempty(dicroticNotchSamples)
        dicroticNotchSecondDerivValues = interp1(sample(200:end), secondDerivative(200:end), dicroticNotchSamples, 'linear');
        scatter(dicroticNotchSamples, dicroticNotchSecondDerivValues, 60, 'bv', 'filled', 'MarkerEdgeColor', 'b', 'LineWidth', 1);
        legendEntries{end+1} = 'Dicrotic Notches';
    end
    legend(legendEntries, 'Location', 'best');
    xlabel('Sample Number');
    ylabel('Second Derivative');
    title('Second Derivative');
    grid on;
    axis tight;
    hold off;
end

% Print statistics
fprintf('\n=== Processing Statistics ===\n');
fprintf('Total samples: %d\n', length(sample));
fprintf('Signal duration: %.2f seconds\n', max(timestamp) / 1000);
fprintf('Sampling rate: %.1f Hz\n', length(sample) / (max(timestamp) / 1000));

if hasPeaks
    fprintf('\n=== Peak Detection Statistics ===\n');
    fprintf('Number of peaks detected: %d\n', height(peaks));
    
    if height(peaks) > 1
        % Calculate RR intervals (time between peaks)
        rrIntervals = diff(peakTimestamps);
        fprintf('Average RR interval: %.2f ms\n', mean(rrIntervals));
        fprintf('Heart rate: %.1f BPM\n', 60000 / mean(rrIntervals));
        fprintf('RR interval std dev: %.2f ms\n', std(rrIntervals));
        
    end
end

fprintf('\n=== Signal Statistics ===\n');
fprintf('Raw signal range: [%.0f, %.0f]\n', min(rawValue), max(rawValue));
fprintf('HPF output range: [%.2f, %.2f]\n', min(hpfOutput), max(hpfOutput));
fprintf('Filtered output range: [%.2f, %.2f]\n', min(filteredOutput), max(filteredOutput));
fprintf('First derivative range: [%.2f, %.2f]\n', min(derivative), max(derivative));
if hasSecondDerivative
    fprintf('Second derivative range: [%.2f, %.2f]\n', min(secondDerivative), max(secondDerivative));
end

fprintf('\nPlotting complete!\n');

