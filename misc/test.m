%% Test plot for serial output from device

figure()
plot((val-140000)); hold on; 
%plot(start); hold on;
plot(peak); hold on;
plot(end1); hold on;
%plot(deriv); hold on;
plot(dn); hold on;
legend('val','peak','end','dn')
