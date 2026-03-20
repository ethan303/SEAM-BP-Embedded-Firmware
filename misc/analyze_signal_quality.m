%% Signal Quality Analysis - PPG Sensor Configurations
% Computes SNR for 950nm and 810nm across all four configs.
clear; clc; close all;

dataRoot = fullfile(fileparts(mfilename('fullpath')), '..', 'gateway_src', 'experimentation_data');
folders = {'10mm_side', '10mm_along', '19mm_side_670', '19mm_along_670'};
wavelengths = {'950nm', '810nm'};
fs = 100;

results = struct();
for ci = 1:length(folders)
    results(ci).name = folders{ci};
    results(ci).snr_950 = [];
    results(ci).snr_810 = [];
end

%% Compute SNR for each file
for ci = 1:length(folders)
    folder = fullfile(dataRoot, folders{ci});
    csvFiles = dir(fullfile(folder, '*.csv'));
    csvFiles = csvFiles(~startsWith({csvFiles.name}, 'OLD'));

    for fi = 1:length(csvFiles)
        data = readtable(fullfile(folder, csvFiles(fi).name), 'VariableNamingRule', 'preserve');
        for wi = 1:2
            sig = data{:, wi+1};
            s = snr(sig, fs);
            if wi == 1
                results(ci).snr_950(end+1) = s;
            else
                results(ci).snr_810(end+1) = s;
            end
        end
    end
end

%% Print results
fprintf('%-18s %-10s %-10s\n', 'Config', '950nm SNR', '810nm SNR');
fprintf('%s\n', repmat('-', 1, 40));
for ci = 1:length(folders)
    fprintf('%-18s %6.2f dB  %6.2f dB\n', folders{ci}, ...
        mean(results(ci).snr_950), mean(results(ci).snr_810));
end

%% Bar chart
figure;
barData = [mean(results(1).snr_950), mean(results(1).snr_810);
           mean(results(2).snr_950), mean(results(2).snr_810);
           mean(results(3).snr_950), mean(results(3).snr_810);
           mean(results(4).snr_950), mean(results(4).snr_810)];
bar(barData);
set(gca, 'XTickLabel', strrep(folders, '_', ' '));
legend(wavelengths, 'Location', 'best');
ylabel('SNR (dB)');
title('PPG Signal Quality: SNR by Configuration');
grid on;
