datafile = "ppg_filtered.csv";
featurefile = "ppg_features.csv";
derivfile = "ppg_derivatives.csv";

ppg_filtered = readtable(datafile);
ppg_features = readtable(featurefile);
ppg_derivatives = readtable(derivfile);
deriv_v = ppg_derivatives{:,1};
filtered_v = ppg_filtered{:,1};
features_v = ppg_features{:,1};
figure; hold on;
plot(filtered_v);
plot(features_v);
plot(deriv_v);
