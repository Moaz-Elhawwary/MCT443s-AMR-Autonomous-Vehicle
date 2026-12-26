clear; clc; close all;

%% Localization Mode Switch (false = Real Car Map-Free MCL | true = Report Ultrasonic X-Reset)
useUltrasonicLandmark = false;

%% Real Floor-Measured Vehicle Parameters (Synced from Autonomous Data 20 Dec settings.py)
wheelDiameter      = 0.0845;
wheelRadius        = wheelDiameter / 2;
wheelbase          = 0.230;
frontLen           = wheelbase / 2;
rearLen            = wheelbase / 2;
trackWidth         = 0.220;
encoderTicksPerRev = 1494;
bodyLength         = 0.333;
bodyWidth          = 0.220;
bodyHeight         = 0.130;
rearOverhang       = 0.044;
frontOverhang      = 0.059;
maxSteerDeg        = 15.0;

%% Speed, Finish-Distance & Safety Parameters (Synced from 20 Dec settings.py)
hiwonderMaxSpeed = 62.25;
maxSpeedMps      = (hiwonderMaxSpeed * 100.0 / encoderTicksPerRev) * pi * wheelDiameter;
fullSpeed        = 1.00 * maxSpeedMps;
laneChangeSpeed  = 0.80 * maxSpeedMps;
finishSpeed      = 1.00 * maxSpeedMps;
switchRange      = 2.00;
stopRange        = 0.25;
confirmReadings  = 6;
stopDistance     = 10.0;
finishCoastM     = 1.0;

%% Steering Parameters (ROS 2 Stanley + IMU Yaw Damping from 20 Dec settings.py)
stanleyK         = 1.0;
stanleyHeadGain  = 1.0;
stanleyYawDamp   = 0.20;
stanleySoftSpeed = 0.30;
laneLookahead    = 0.90;

%% Track Configuration
trackLength  = 10.0;
laneWidth    = 0.40;
numLanes     = 1;
obsPositions = [4.0, -0.20;
                8.0, +0.20];
obsSize      = [0.22, 0.22, 0.25];

%% Initial Pose [x; y; theta; psi]
if numLanes == 2
    initPose = [0.2; -0.20; 0; 0];
else
    initPose = [0.2; -0.05; deg2rad(5); 0];
end

%% Store Config Struct for 3D Viewer & Markov MCL Block
trackConfig.trackLength           = trackLength;
trackConfig.laneWidth             = laneWidth;
trackConfig.numLanes              = numLanes;
trackConfig.obsPositions          = obsPositions;
trackConfig.obsSize               = obsSize;
trackConfig.wheelRadius           = wheelRadius;
trackConfig.wheelbase             = wheelbase;
trackConfig.trackWidth            = trackWidth;
trackConfig.bodyLength            = bodyLength;
trackConfig.bodyWidth             = bodyWidth;
trackConfig.bodyHeight            = bodyHeight;
trackConfig.rearOverhang          = rearOverhang;
trackConfig.frontOverhang         = frontOverhang;
trackConfig.maxSteerDeg           = maxSteerDeg;
trackConfig.initPose              = initPose;
trackConfig.useUltrasonicLandmark = useUltrasonicLandmark;

%% Build Official Driving Scenario (Virtual Environment for OV5647 & HC-SR04)
scenario = drivingScenario('SampleTime', 0.05);
roadCenters = [0, 0, 0; trackLength, 0, 0];

if numLanes == 2
    blackTape = [laneMarking('Solid', 'Color', [0 0 0], 'Width', 0.019), ...
                 laneMarking('Solid', 'Color', [0 0 0], 'Width', 0.019), ...
                 laneMarking('Solid', 'Color', [0 0 0], 'Width', 0.019)];
    laneSpec = lanespec(2, 'Width', laneWidth, 'Marking', blackTape);
else
    blackTape = [laneMarking('Solid', 'Color', [0 0 0], 'Width', 0.019), ...
                 laneMarking('Solid', 'Color', [0 0 0], 'Width', 0.019)];
    laneSpec = lanespec(1, 'Width', laneWidth, 'Marking', blackTape);
end
road(scenario, roadCenters, 'Lanes', laneSpec);

egoCar = vehicle(scenario, 'ClassID', 1, ...
    'Length', bodyLength, 'Width', bodyWidth, 'Height', bodyHeight, ...
    'RearOverhang', rearOverhang, 'FrontOverhang', frontOverhang, ...
    'Position', [initPose(1), initPose(2), 0], ...
    'Yaw', rad2deg(initPose(3)), ...
    'PlotColor', [0.85, 0.88, 0.92], ...
    'Mesh', driving.scenario.carMesh);

if numLanes == 2 && ~isempty(obsPositions)
    for i = 1:size(obsPositions, 1)
        actor(scenario, 'ClassID', 5, ...
            'Length', obsSize(1), 'Width', obsSize(2), 'Height', obsSize(3), ...
            'Position', [obsPositions(i, 1), obsPositions(i, 2), 0], ...
            'PlotColor', [0.76, 0.55, 0.35]);
    end
end

%% Ego Vehicle Simulink Bus & Ultrasonic Actor Profiles
busInfo = Simulink.Bus.createObject(driving.scenario.internal.defaultActorPose);
BusEgoActor = eval(busInfo.busName);
ultProfiles = actorProfiles(scenario);
