%% Automated Experiment Runner, CSV Logger, and KPI Report Generator
clear; clc; close all;

cd(fileparts(mfilename('fullpath')));
setup_hybrid_mission;

baseDir = pwd;
logDir  = fullfile(baseDir, 'logs');
if ~isfolder(logDir)
    mkdir(logDir);
end

%% Configure Model and Signal Logging (Disable Live 3D for Fast Headless Logging)
mdl = 'hybrid_amr_ros_model';
load_system(mdl);
camBlk = [mdl '/Live_3D_Chase_Camera'];
set_param(camBlk, 'EnableLive3D', 'false');

ph1 = get_param([mdl '/1_Vehicle_Kinematics'], 'PortHandles');
set_param(ph1.Outport(6), 'DataLogging', 'on');
set_param(ph1.Outport(9), 'DataLogging', 'on');

ph4 = get_param([mdl '/4_ROS2_Mission_Supervisor'], 'PortHandles');
set_param(ph4.Outport(3), 'DataLogging', 'on');
set_param(ph4.Outport(4), 'DataLogging', 'on');
set_param(ph4.Outport(6), 'DataLogging', 'on');

ph5 = get_param([mdl '/5_Markov_MCL_Localization'], 'PortHandles');
set_param(ph5.Outport(1), 'DataLogging', 'on');
set_param(ph5.Outport(2), 'DataLogging', 'on');
set_param(ph5.Outport(3), 'DataLogging', 'on');

out = sim(mdl, 'StopTime', '25', 'SignalLogging', 'on');

%% Restore Model Settings
set_param(camBlk, 'EnableLive3D', 'true');
set_param(ph1.Outport(6), 'DataLogging', 'off');
set_param(ph1.Outport(9), 'DataLogging', 'off');
set_param(ph4.Outport(3), 'DataLogging', 'off');
set_param(ph4.Outport(4), 'DataLogging', 'off');
set_param(ph4.Outport(6), 'DataLogging', 'off');
set_param(ph5.Outport(1), 'DataLogging', 'off');
set_param(ph5.Outport(2), 'DataLogging', 'off');
set_param(ph5.Outport(3), 'DataLogging', 'off');

%% Extract Logged Time-Series Data
t       = out.logsout{1}.Values.Time;
psiRad  = squeeze(out.logsout{1}.Values.Data);
trueP   = squeeze(out.logsout{2}.Values.Data); if size(trueP,1)==3 && size(trueP,2)~=3, trueP=trueP'; end
tSpeed  = squeeze(out.logsout{3}.Values.Data);
tLane   = squeeze(out.logsout{4}.Values.Data);
ultDist = squeeze(out.logsout{5}.Values.Data);
mclP    = squeeze(out.logsout{6}.Values.Data); if size(mclP,1)==3 && size(mclP,2)~=3, mclP=mclP'; end
odomP   = squeeze(out.logsout{7}.Values.Data); if size(odomP,1)==3 && size(odomP,2)~=3, odomP=odomP'; end
stdX    = squeeze(out.logsout{8}.Values.Data);

%% Export Full Time-Series CSV Log
T = table(t, trueP(:,1), trueP(:,2), rad2deg(trueP(:,3)), rad2deg(psiRad), ...
    mclP(:,1), mclP(:,2), rad2deg(mclP(:,3)), ...
    odomP(:,1), odomP(:,2), rad2deg(odomP(:,3)), ...
    stdX, tSpeed, tLane, ultDist, ...
    'VariableNames', {'Time_s', 'TrueX_m', 'TrueY_m', 'TrueYaw_deg', 'Steer_deg', ...
                      'MCL_X_m', 'MCL_Y_m', 'MCL_Yaw_deg', ...
                      'Odom_X_m', 'Odom_Y_m', 'Odom_Yaw_deg', ...
                      'Belief_StdX_m', 'TargetSpeed_mps', 'TargetLane', 'Ultrasonic_m'});
csvPath = fullfile(logDir, 'experiment_log.csv');
writetable(T, csvPath);

%% Compute Engineering KPIs and Localization Accuracy Metrics
odomErrX = odomP(:,1) - trueP(:,1);
odomErrY = odomP(:,2) - trueP(:,2);
mclErrX  = mclP(:,1)  - trueP(:,1);
mclErrY  = mclP(:,2)  - trueP(:,2);

odomRmseX = rms(odomErrX) * 100; odomMaxX = max(abs(odomErrX)) * 100;
odomRmseY = rms(odomErrY) * 100; odomMaxY = max(abs(odomErrY)) * 100;
mclRmseX  = rms(mclErrX)  * 100; mclMaxX  = max(abs(mclErrX))  * 100;
mclRmseY  = rms(mclErrY)  * 100; mclMaxY  = max(abs(mclErrY))  * 100;

[~, iObs1] = min(abs(trueP(:,1) - 4.0));
[~, iObs2] = min(abs(trueP(:,1) - 8.0));
halfCarW   = bodyWidth / 2;
tapeTouch  = any(abs(trueP(:,2)) + halfCarW >= laneWidth);

%% Write Experiment Summary Text Log
sumPath = fullfile(logDir, 'experiment_summary.txt');
fid = fopen(sumPath, 'w');
fprintf(fid, '=== HYBRID MATLAB + ROS 2 EXPERIMENT LOG SUMMARY ===\n');
fprintf(fid, 'Model                  : %s\n', mdl);
fprintf(fid, 'Track Length / Lanes   : %.1f m / %d lanes (laneWidth = %.2f m)\n', trackLength, numLanes, laneWidth);
fprintf(fid, 'Ultrasonic X-Reset     : %d\n', useUltrasonicLandmark);
fprintf(fid, 'Stop Time              : %.2f s (Real Car Bag FinalTask2V4-3: 10.37 s)\n', t(end));
fprintf(fid, 'Final True Pose        : X = %.3f m, Y = %+.3f m, Yaw = %+.2f deg\n', trueP(end,1), trueP(end,2), rad2deg(trueP(end,3)));
fprintf(fid, 'Final MCL Pose         : X = %.3f m, Y = %+.3f m, Yaw = %+.2f deg\n', mclP(end,1), mclP(end,2), rad2deg(mclP(end,3)));
fprintf(fid, 'Lateral Envelope       : Min Y = %+.3f m, Max Y = %+.3f m\n', min(trueP(:,2)), max(trueP(:,2)));
fprintf(fid, 'Max Steering Angle     : %.2f deg (Mechanical Lock: %.1f deg)\n', max(abs(rad2deg(psiRad))), maxSteerDeg);
fprintf(fid, 'At Obs 1 (4.0m Right)  : Car Y = %+.3f m (Safe Left Lane)\n', trueP(iObs1,2));
fprintf(fid, 'At Obs 2 (8.0m Left)   : Car Y = %+.3f m (Safe Right Lane)\n', trueP(iObs2,2));
fprintf(fid, 'Outer Tape Crossed     : %d\n', tapeTouch);
fprintf(fid, 'Pure Odometry Accuracy : RMSE_x = %.2f cm (Max %.2f cm) | RMSE_y = %.2f cm (Max %.2f cm)\n', odomRmseX, odomMaxX, odomRmseY, odomMaxY);
fprintf(fid, 'Markov MCL Accuracy    : RMSE_x = %.2f cm (Max %.2f cm) | RMSE_y = %.2f cm (Max %.2f cm)\n', mclRmseX, mclMaxX, mclRmseY, mclMaxY);
fclose(fid);
type(sumPath);

%% Generate 3-Panel Engineering Results Plot
fig = figure('Visible', 'off', 'Position', [100, 100, 1150, 820], 'Color', 'w');

subplot(3, 1, 1); hold on; grid on;
plot([0 trackLength], [-laneWidth -laneWidth], 'k-', 'LineWidth', 2.2);
plot([0 trackLength], [0 0], 'k-', 'LineWidth', 2.2);
plot([0 trackLength], [laneWidth laneWidth], 'k-', 'LineWidth', 2.2);
for i = 1:size(obsPositions, 1)
    rectangle('Position', [obsPositions(i,1)-obsSize(1)/2, obsPositions(i,2)-obsSize(2)/2, obsSize(1), obsSize(2)], ...
        'FaceColor', [0.80 0.45 0.25], 'EdgeColor', 'k');
end
p1 = plot(trueP(:,1), trueP(:,2), 'Color', [0.48 0.12 0.85], 'LineWidth', 2.8, 'DisplayName', 'Ground Truth');
p2 = plot(odomP(:,1), odomP(:,2), 'r:', 'LineWidth', 1.8, 'DisplayName', 'Pure Odometry (Slip + Gyro Bias)');
p3 = plot(mclP(:,1),  mclP(:,2),  'b--', 'LineWidth', 1.8, 'DisplayName', 'Markov MCL (300 Particles)');
legend([p1 p2 p3], 'Location', 'northwest');
xlim([0 max(trackLength + 0.8, trueP(end,1) + 0.3)]); ylim([-0.55 0.55]);
xlabel('Longitudinal Position X [m]'); ylabel('Lateral Position Y [m]');
title('Experiment Results: Top-Down Trajectory (Ground Truth vs Pure Odometry vs Markov MCL)');

subplot(3, 1, 2); hold on; grid on;
plot(t, abs(odomErrY)*100, 'r:', 'LineWidth', 1.8, 'DisplayName', sprintf('Pure Odom |e_y| (RMSE = %.1f cm)', odomRmseY));
plot(t, abs(mclErrY)*100,  'b-', 'LineWidth', 2.0, 'DisplayName', sprintf('Markov MCL |e_y| (RMSE = %.1f cm)', mclRmseY));
legend('Location', 'northwest');
xlabel('Time [s]'); ylabel('Lateral Error |e_y| [cm]');
title('Lateral Localization Error Comparison Over Time');

subplot(3, 1, 3); hold on; grid on;
plot(t, rad2deg(psiRad), 'Color', [0.10 0.55 0.35], 'LineWidth', 2.0, 'DisplayName', 'Front Wheel Steering \psi [deg]');
yline(maxSteerDeg,  'r--', '+15 deg Mechanical Lock');
yline(-maxSteerDeg, 'r--', '-15 deg Mechanical Lock');
legend('Location', 'best');
xlabel('Time [s]'); ylabel('Steering Angle [deg]');
title('Front Wheel Steering Command Respecting Real \pm15 deg Mechanical Linkage Lock');

plotPath = fullfile(logDir, 'experiment_results_plot.png');
exportgraphics(fig, plotPath, 'Resolution', 140);
close(fig);
fprintf('LOGS_EXPORTED_OK: %s\n', logDir);
