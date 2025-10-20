% Elise Muery
% 10/2/25
% CPE 495 - Senior Design
% Pan-Tompkins QRS Algorithm Test

clc; clear; close all;

% path to the dataset
path = 'C:\Users\ebug4\Downloads\ptb-xl\ptb-xl';

cd (path);

% can be changed to 100 to access the records100 folder
sampling_rate = 500; 

% read csv as a table
database = readtable(fullfile(path, 'ptbxl_database.csv'));
num_records = height(database);
waveforms = cell(num_records, 1);


% convert scp-codes into MATLAB struct 
for i = 1:num_records
    scp_str = database.scp_codes{i};
    scp_str = strrep(scp_str, '''', '"');
    database.scp_codes{i} = jsondecode(scp_str);
end


for i = 1:num_records
    % Choose the appropriate column for sampling rate
    if sampling_rate == 100
        filename = database.filename_lr{i};  % cell contents → string
    else
        filename = database.filename_hr{i};
    end
% get the signal value from file 
    record_name = fullfile(path, filename);
    record_name = strrep(record_name, '/', filesep);
    if ~exist([record_name '.dat'], 'file') || ~exist([record_name '.hea'], 'file')
    error('File not found or inaccessible: %s', record_name);
end
    [signal, Fs, tm] = rdsamp(record_name);
    waveforms{i} = signal;
end

ecg1 = waveforms{1};
figure;
num_leads = size(ecg1, 2);
for lead = 1:num_leads
    subplot(num_leads,1,lead)
    plot(ecg1(:,lead))
    title(['Lead ' num2str(lead)])
    xlabel('Sample')
    ylabel('mV')  % assuming signal is in millivolts
end
sgtitle('First ECG Record')




