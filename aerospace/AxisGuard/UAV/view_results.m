function view_results()
% Inspect the numerical traces exported by simulate.py. No toolboxes.
% MATLAB runtime not available for verification during preparation.
root = fileparts(mfilename('fullpath'));
modes = {'PD','PID','PID-AW'};
figure('Name','UAV saturation experiment');
tiledlayout(2,2);
for i=1:3
    a = readmatrix(fullfile(root,'RESULTS',['stress_' modes{i} '.csv']));
    t = a(:,1);
    nexttile(1); hold on; plot(t,a(:,3),'DisplayName',modes{i}); ylabel('Altitude (m)');
    nexttile(2); hold on; plot(t,a(:,11),'DisplayName',modes{i}); ylabel('Integral acceleration (m/s^2)');
    nexttile(3); hold on; plot(t,a(:,8)+a(:,9),'DisplayName',modes{i}); ylabel('Total thrust (N)');
    nexttile(4); hold on; plot(t,a(:,15)*180/pi,'DisplayName',modes{i}); ylabel('Pitch command (deg)');
end
nexttile(1); plot(t,a(:,18),'k--','DisplayName','Reference');
nexttile(3); yline(17,'--','Thrust cap');
for i=1:4
    nexttile(i); xlabel('Time (s)'); grid on; legend('Location','best');
end
end
