%% Real-Time 1x Video & Localization Report Plot Generator for Hybrid MATLAB + ROS 2 Model
clear; clc; close all;

cd(fileparts(mfilename('fullpath')));
setup_hybrid_mission;

%% Recording Configuration
modelName = 'hybrid_amr_ros_model';
videoFile = 'hybrid_amr_realtime.mp4';
fps       = 20;

%% Run Simulation Fast Without Live 3D Rendering
load_system(modelName);
camBlock = [modelName '/Live_3D_Chase_Camera'];
set_param(camBlock, 'EnableLive3D', 'false');

ph1 = get_param([modelName '/1_Vehicle_Kinematics'], 'PortHandles');
set_param(ph1.Outport(7), 'DataLogging', 'on');
set_param(ph1.Outport(8), 'DataLogging', 'on');
set_param(ph1.Outport(9), 'DataLogging', 'on');

ph4 = get_param([modelName '/4_ROS2_Mission_Supervisor'], 'PortHandles');
set_param(ph4.Outport(4), 'DataLogging', 'on');
set_param(ph4.Outport(6), 'DataLogging', 'on');

ph5 = get_param([modelName '/5_Markov_MCL_Localization'], 'PortHandles');
set_param(ph5.Outport(1), 'DataLogging', 'on');
set_param(ph5.Outport(2), 'DataLogging', 'on');
set_param(ph5.Outport(3), 'DataLogging', 'on');

fprintf('Running hybrid simulation (%s)...\n', modelName);
out = sim(modelName, 'StopTime', '30', 'SignalLogging', 'on');

set_param(camBlock, 'EnableLive3D', 'true');
set_param(ph1.Outport(7), 'DataLogging', 'off');
set_param(ph1.Outport(8), 'DataLogging', 'off');
set_param(ph1.Outport(9), 'DataLogging', 'off');
set_param(ph4.Outport(4), 'DataLogging', 'off');
set_param(ph4.Outport(6), 'DataLogging', 'off');
set_param(ph5.Outport(1), 'DataLogging', 'off');
set_param(ph5.Outport(2), 'DataLogging', 'off');
set_param(ph5.Outport(3), 'DataLogging', 'off');

%% Extract Logged Signals
pos   = squeeze(out.logsout{1}.Values.Data); if size(pos,1)==3 && size(pos,2)~=3, pos=pos'; end
t     = out.logsout{1}.Values.Time;
yaw   = squeeze(out.logsout{2}.Values.Data);
trueP = squeeze(out.logsout{3}.Values.Data); if size(trueP,1)==3 && size(trueP,2)~=3, trueP=trueP'; end
lane  = squeeze(out.logsout{4}.Values.Data);
ult   = squeeze(out.logsout{5}.Values.Data);
mclP  = squeeze(out.logsout{6}.Values.Data); if size(mclP,1)==3 && size(mclP,2)~=3, mclP=mclP'; end
odomP = squeeze(out.logsout{7}.Values.Data); if size(odomP,1)==3 && size(odomP,2)~=3, odomP=odomP'; end
stdX  = squeeze(out.logsout{8}.Values.Data);

%% Render Exact 1x Real-Time MP4 Video (20 FPS)
fprintf('Recording %d frames (%.2f s real-time) to %s...\n', numel(t), t(end), videoFile);
vw = VideoWriter(videoFile, 'MPEG-4');
vw.FrameRate = fps;
vw.Quality   = 95;
open(vw);

viz = HybridChaseCamera3D;
viz.EnableLive3D = true;
viz.ForceRender  = true;

for k = 1:numel(t)
    step(viz, [pos(k, 1); pos(k, 2)], yaw(k), lane(k), ult(k));
    drawnow;
    fig = findobj('Type', 'figure', 'Tag', 'ChaseCamera3DViewer');
    writeVideo(vw, getframe(fig(1)));
end

close(vw);
release(viz);
fprintf('Done! Real-time 1x video saved: %s (Duration: %.2f s)\n', fullfile(pwd, videoFile), t(end));

%% Display Trajectory & Markov MCL Comparison Report Figure
figure('Name', 'Hybrid MATLAB + ROS 2 Localization Report', 'Color', 'w', 'Position', [120, 120, 1050, 620]);
subplot(2, 1, 1); hold on; grid on;
if numLanes == 2
    plot([0 trackLength], [-laneWidth -laneWidth], 'k-', 'LineWidth', 2.5);
    plot([0 trackLength], [0 0], 'k-', 'LineWidth', 2.5);
    plot([0 trackLength], [laneWidth laneWidth], 'k-', 'LineWidth', 2.5);
    for i = 1:size(obsPositions, 1)
        rectangle('Position', [obsPositions(i,1)-obsSize(1)/2, obsPositions(i,2)-obsSize(2)/2, obsSize(1), obsSize(2)], ...
            'FaceColor', [0.80, 0.45, 0.25], 'EdgeColor', 'k');
    end
else
    plot([0 trackLength], [-laneWidth/2 -laneWidth/2], 'k-', 'LineWidth', 2.5);
    plot([0 trackLength], [laneWidth/2 laneWidth/2], 'k-', 'LineWidth', 2.5);
end
p1 = plot(trueP(:,1), trueP(:,2), 'Color', [0.48 0.12 0.85], 'LineWidth', 3.0, 'DisplayName', 'Ground Truth');
p2 = plot(odomP(:,1), odomP(:,2), 'r:', 'LineWidth', 2.0, 'DisplayName', 'Pure Odometry (Slip + Drift)');
p3 = plot(mclP(:,1),  mclP(:,2),  'b--', 'LineWidth', 1.8, 'DisplayName', 'Hybrid Markov MCL');
legend([p1 p2 p3], 'Location', 'northwest');
xlim([0 trackLength + 0.2]); ylim([-0.55 0.55]);
xlabel('Longitudinal Position X [m]'); ylabel('Lateral Position Y [m]');
title('Hybrid MATLAB + ROS 2 (Stanley Controller | Real 15 deg Steering Lock)');

subplot(2, 1, 2); hold on; grid on;
plot(trueP(:,1), stdX * 100, 'b-', 'LineWidth', 2.2);
for i = 1:size(obsPositions, 1)
    xline(obsPositions(i,1), 'r--', sprintf('Obs %d (%.0fm)', i, obsPositions(i,1)), 'LabelVerticalAlignment', 'bottom');
end
xlabel('Longitudinal Position X [m]'); ylabel('Belief Std \sigma_x [cm]');
title('Hybrid Markov MCL Longitudinal Uncertainty \sigma_x');
