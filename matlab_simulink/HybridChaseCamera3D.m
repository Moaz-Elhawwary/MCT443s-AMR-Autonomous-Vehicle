classdef HybridChaseCamera3D < matlab.System
    %% Live 3D Articulated CAD Chase Camera Viewer (Hybrid MATLAB + ROS 2)

    properties (Nontunable)
        EnableLive3D = true;
        ForceRender  = false;
    end

    properties (Access = private)
        FigHandle
        AxHandle
        HudHandle
        CarRoot
        SteerFL
        SteerFR
        WheelFL
        WheelFR
        WheelRL
        WheelRR
        WheelRadius
        Wheelbase
        TrackWidth
        PrevPos
        PrevYawRad
        WheelAngle
        SteerAngle
        MaxSteerRad
        CtrlName
        IsFirstStep
    end

    methods (Access = protected)
        function setupImpl(obj)
            if ~obj.EnableLive3D || (~obj.ForceRender && ~usejava('desktop'))
                return;
            end

            cfg = evalin('base', 'trackConfig');
            obj.WheelRadius = cfg.wheelRadius;
            obj.Wheelbase   = cfg.wheelbase;
            obj.TrackWidth  = cfg.trackWidth;
            if isfield(cfg, 'maxSteerDeg'), obj.MaxSteerRad = deg2rad(cfg.maxSteerDeg); else, obj.MaxSteerRad = deg2rad(15); end
            obj.CtrlName = 'ROS2-Stanley';
            obj.PrevPos     = [cfg.initPose(1), cfg.initPose(2)];
            obj.PrevYawRad  = cfg.initPose(3);
            obj.WheelAngle  = 0;
            obj.SteerAngle  = 0;
            obj.IsFirstStep = true;

            %% Create Figure and Lit 3D Axes with Anti-Aliasing
            bgCol = [0.18, 0.22, 0.28];
            existing = findobj('Type', 'figure', 'Tag', 'ChaseCamera3DViewer');
            if ~isempty(existing)
                obj.FigHandle = figure(existing(1));
                clf(obj.FigHandle);
                set(obj.FigHandle, 'Color', bgCol, 'GraphicsSmoothing', 'on');
            else
                obj.FigHandle = figure('Name', '3D Autonomous Chase Camera View', ...
                    'Tag', 'ChaseCamera3DViewer', 'Color', bgCol, ...
                    'GraphicsSmoothing', 'on', ...
                    'Position', [100, 100, 1100, 640]);
            end

            obj.AxHandle = axes('Parent', obj.FigHandle, ...
                'Position', [0.00, 0.00, 1.00, 0.92], ...
                'Color', bgCol, ...
                'Projection', 'perspective', ...
                'SortMethod', 'depth', ...
                'DataAspectRatio', [1, 1, 1], ...
                'XLim', [-1.5, cfg.trackLength + 2.5], ...
                'YLim', [-2.5, 2.5], ...
                'ZLim', [-0.05, 1.5], ...
                'XLimMode', 'manual', 'YLimMode', 'manual', 'ZLimMode', 'manual', ...
                'XTick', [], 'YTick', [], 'ZTick', [], ...
                'Box', 'off', 'Visible', 'off');
            hold(obj.AxHandle, 'on');

            %% Build Track, Black Tape Lanes, and Cardboard Obstacles
            obj.buildEnvironment(cfg);

            %% Build Articulated Real CAD Vehicle with Spinning & Steering Wheels
            obj.buildVehicle(cfg);

            %% Configure 3D Studio Lighting
            light('Parent', obj.AxHandle, 'Position', [4, -5, 8], ...
                'Style', 'infinite', 'Color', [1.0, 0.99, 0.96]);
            light('Parent', obj.AxHandle, 'Position', [-4, 6, 5], ...
                'Style', 'infinite', 'Color', [0.65, 0.74, 0.86]);
            lighting(obj.AxHandle, 'gouraud');
            camva(obj.AxHandle, 35);

            obj.HudHandle = annotation(obj.FigHandle, 'textbox', [0.02, 0.93, 0.96, 0.055], ...
                'String', '3D Autonomous Chase Camera', ...
                'Color', [0.95, 0.97, 1.0], 'BackgroundColor', [0.14, 0.17, 0.22], 'EdgeColor', 'none', ...
                'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle', ...
                'FontSize', 11, 'FontWeight', 'bold', 'Interpreter', 'none');

            obj.updateTransforms(cfg.initPose(1), cfg.initPose(2), cfg.initPose(3));
        end

        function stepImpl(obj, pos, yawDeg, targetLane, ultDist)
            if ~obj.EnableLive3D || isempty(obj.FigHandle) || ~isvalid(obj.FigHandle)
                return;
            end

            x      = double(pos(1));
            y      = double(pos(2));
            yawRad = deg2rad(double(yawDeg));

            %% Compute Physical Wheel Spin and Ackermann Steering Angle
            if obj.IsFirstStep
                obj.IsFirstStep = false;
                speedEst = 0;
            else
                dx = x - obj.PrevPos(1);
                dy = y - obj.PrevPos(2);
                ds = hypot(dx, dy);
                dirSign = sign(dx * cos(yawRad) + dy * sin(yawRad));
                if dirSign == 0
                    dirSign = 1;
                end
                obj.WheelAngle = obj.WheelAngle + dirSign * (ds / obj.WheelRadius);

                dYaw = atan2(sin(yawRad - obj.PrevYawRad), cos(yawRad - obj.PrevYawRad));
                if ds > 1e-4
                    rawSteer = atan2(obj.Wheelbase * dYaw, ds);
                    rawSteer = max(min(rawSteer, obj.MaxSteerRad), -obj.MaxSteerRad);
                else
                    rawSteer = 0;
                end
                obj.SteerAngle = 0.65 * obj.SteerAngle + 0.35 * rawSteer;
                speedEst = ds / 0.05;
            end

            obj.PrevPos    = [x, y];
            obj.PrevYawRad = yawRad;

            obj.updateTransforms(x, y, yawRad);

            %% Update Live HUD Title
            if targetLane == 1
                laneStr = 'LEFT LANE';
            else
                laneStr = 'RIGHT LANE';
            end

            if ultDist < 3.0
                obsStr = sprintf('OBSTACLE %.2f m', ultDist);
            else
                obsStr = 'CLEAR';
            end

            set(obj.HudHandle, 'String', sprintf('[%s]  X=%.2fm | Y=%+.2fm | V=%.2fm/s | Steer=%+.1f deg | %s | US: %s', ...
                obj.CtrlName, x, y, speedEst, rad2deg(obj.SteerAngle), laneStr, obsStr));
            drawnow limitrate;
        end

        function num = getNumInputsImpl(~)
            num = 4;
        end

        function num = getNumOutputsImpl(~)
            num = 0;
        end

        function [n1, n2, n3, n4] = getInputNamesImpl(~)
            n1 = 'Position';
            n2 = 'YawDeg';
            n3 = 'TargetLane';
            n4 = 'UltrasonicDist';
        end
    end

    methods (Access = private)
        function buildEnvironment(obj, cfg)
            ax = obj.AxHandle;
            L  = cfg.trackLength;
            W  = cfg.laneWidth * cfg.numLanes;

            %% Floor Surroundings (Medium-Dark Slate for High Contrast)
            patch(ax, [-1.5, L + 2.5, L + 2.5, -1.5], [-2.5, -2.5, 2.5, 2.5], ...
                [-0.008, -0.008, -0.008, -0.008], [0.34, 0.37, 0.42], ...
                'EdgeColor', 'none', 'AmbientStrength', 0.65, 'DiffuseStrength', 0.45, 'SpecularStrength', 0.0);

            %% Road Surface (Medium Lab Concrete Gray)
            halfW = W / 2;
            patch(ax, [0, L, L, 0], [-halfW - 0.05, -halfW - 0.05, halfW + 0.05, halfW + 0.05], ...
                [0, 0, 0, 0], [0.56, 0.59, 0.62], ...
                'EdgeColor', 'none', 'AmbientStrength', 0.6, 'DiffuseStrength', 0.55, 'SpecularStrength', 0.05);

            %% Black Electrical Tape Lane Boundaries
            if cfg.numLanes == 2
                tapeYs = [-cfg.laneWidth, 0, cfg.laneWidth];
            else
                tapeYs = [-cfg.laneWidth / 2, cfg.laneWidth / 2];
            end
            tw = 0.012;
            for k = 1:numel(tapeYs)
                yk = tapeYs(k);
                patch(ax, [0, L, L, 0], [yk - tw, yk - tw, yk + tw, yk + tw], ...
                    [0.0035, 0.0035, 0.0035, 0.0035], [0.05, 0.05, 0.06], ...
                    'EdgeColor', 'none', 'AmbientStrength', 0.4, 'DiffuseStrength', 0.4, 'SpecularStrength', 0.15);
            end

            %% Subtle 1-Meter Distance Markers for Speed Perception
            for xm = 1:floor(L)
                plot3(ax, [xm, xm], [-halfW - 0.05, halfW + 0.05], [0.002, 0.002], ...
                    'Color', [0.47, 0.50, 0.53], 'LineWidth', 0.85);
            end

            %% 3D Cardboard Box Obstacles
            if cfg.numLanes == 2 && ~isempty(cfg.obsPositions)
                for i = 1:size(cfg.obsPositions, 1)
                    obj.drawCardboardBox(cfg.obsPositions(i, 1), cfg.obsPositions(i, 2), cfg.obsSize);
                end
            end
        end

        function drawCardboardBox(obj, cx, cy, sz)
            ax = obj.AxHandle;
            hx = sz(1) / 2;
            hy = sz(2) / 2;
            hz = sz(3);

            V = [cx - hx, cy - hy, 0;
                 cx + hx, cy - hy, 0;
                 cx + hx, cy + hy, 0;
                 cx - hx, cy + hy, 0;
                 cx - hx, cy - hy, hz;
                 cx + hx, cy - hy, hz;
                 cx + hx, cy + hy, hz;
                 cx - hx, cy + hy, hz];

            F = [1, 2, 6, 5;
                 2, 3, 7, 6;
                 3, 4, 8, 7;
                 4, 1, 5, 8;
                 5, 6, 7, 8];

            patch('Parent', ax, 'Vertices', V, 'Faces', F, ...
                'FaceColor', [0.76, 0.55, 0.33], ...
                'EdgeColor', [0.46, 0.31, 0.16], 'LineWidth', 0.8, ...
                'AmbientStrength', 0.55, 'DiffuseStrength', 0.7, 'SpecularStrength', 0.05);

            %% Top Packing Tape Stripe
            patch('Parent', ax, ...
                'XData', [cx - hx, cx + hx, cx + hx, cx - hx], ...
                'YData', [cy - 0.022, cy - 0.022, cy + 0.022, cy + 0.022], ...
                'ZData', [hz + 0.001, hz + 0.001, hz + 0.001, hz + 0.001], ...
                'FaceColor', [0.85, 0.72, 0.52], 'EdgeColor', 'none');
        end

        function buildVehicle(obj, ~)
            ax = obj.AxHandle;
            obj.CarRoot = hgtransform('Parent', ax);

            %% Opaque Ground Contact Shadow Under Car (Below Black Tape at Z=0.0035)
            angS = linspace(0, 2 * pi, 32);
            patch('Parent', obj.CarRoot, ...
                'XData', 0.115 + 0.175 * cos(angS), ...
                'YData', (obj.TrackWidth / 2 + 0.020) * sin(angS), ...
                'ZData', 0.0018 * ones(size(angS)), ...
                'FaceColor', [0.40, 0.42, 0.46], 'EdgeColor', 'none', ...
                'AmbientStrength', 0.85, 'DiffuseStrength', 0.15, 'SpecularStrength', 0.0);

            %% Clean Razor-Sharp 3D-Printed White Chassis (Matching Real CAD)
            wCol    = [0.95, 0.96, 0.98];
            wSub    = [0.87, 0.89, 0.92];
            darkCol = [0.13, 0.14, 0.16];
            blueBat = [0.09, 0.38, 0.86];
            silvCol = [0.76, 0.79, 0.83];

            %% Lower Base Plate and Front Steering Bay
            obj.drawCrispBox(obj.CarRoot, [0.110, 0, 0.025], [0.308, 0.112, 0.006], wCol, wCol);
            obj.drawCrispBox(obj.CarRoot, [0.222, 0, 0.042], [0.084, 0.096, 0.026], wCol, wCol);

            %% Dual Rear JGA25-371 DC Motors + Shafts & Hex Couplers Connected to Wheels
            halfT = obj.TrackWidth / 2;
            R     = obj.WheelRadius;
            wb    = obj.Wheelbase;
            obj.drawCylinderYSeg(obj.CarRoot, 0.000, R, 0.0125, +0.020, +0.062, silvCol);
            obj.drawCylinderYSeg(obj.CarRoot, 0.000, R, 0.0115, +0.011, +0.020, darkCol);
            obj.drawCylinderYSeg(obj.CarRoot, 0.000, R, 0.0040, +0.062, +halfT, silvCol);
            obj.drawCylinderYSeg(obj.CarRoot, 0.000, R, 0.0075, +(halfT - 0.024), +(halfT - 0.012), [0.85, 0.68, 0.20]);
            obj.drawCylinderYSeg(obj.CarRoot, 0.000, R, 0.0125, -0.062, -0.020, silvCol);
            obj.drawCylinderYSeg(obj.CarRoot, 0.000, R, 0.0115, -0.020, -0.011, darkCol);
            obj.drawCylinderYSeg(obj.CarRoot, 0.000, R, 0.0040, -halfT, -0.062, silvCol);
            obj.drawCylinderYSeg(obj.CarRoot, 0.000, R, 0.0075, -(halfT - 0.012), -(halfT - 0.024), [0.85, 0.68, 0.20]);

            %% Front Steering Axle, Knuckles, and Hub Shafts Connected to Front Wheels
            obj.drawCylinderYSeg(obj.CarRoot, wb, R, 0.0045, -halfT, +halfT, silvCol);
            obj.drawCrispBox(obj.CarRoot, [wb, +(halfT - 0.028), R], [0.018, 0.014, 0.020], darkCol, darkCol);
            obj.drawCrispBox(obj.CarRoot, [wb, -(halfT - 0.028), R], [0.018, 0.014, 0.020], darkCol, darkCol);

            %% Blue LiPo Battery Pack and Black MG996R Steering Servo
            obj.drawCrispBox(obj.CarRoot, [0.074, 0, 0.043], [0.090, 0.074, 0.026], blueBat, blueBat);
            obj.drawCrispBox(obj.CarRoot, [0.158, 0, 0.052], [0.040, 0.026, 0.044], darkCol, darkCol);

            %% Vertical Pillars of the 2-Tier White Frame
            pillarXs = [-0.040, 0.046, 0.132];
            pillarYs = [-0.053, 0.053];
            for px = pillarXs
                for py = pillarYs
                    obj.drawCrispBox(obj.CarRoot, [px, py, 0.046], [0.007, 0.007, 0.035], wCol, wCol);
                    obj.drawCrispBox(obj.CarRoot, [px, py, 0.089], [0.007, 0.007, 0.034], wCol, wCol);
                end
            end

            %% Side Frame Perimeter Rails and Rear Bumper Crossbars
            for py = pillarYs
                obj.drawCrispBox(obj.CarRoot, [0.046, py, 0.068], [0.182, 0.008, 0.007], wCol, wCol);
                obj.drawCrispBox(obj.CarRoot, [0.046, py, 0.110], [0.182, 0.008, 0.007], wCol, wCol);
            end
            for px = [-0.040, 0.132]
                obj.drawCrispBox(obj.CarRoot, [px, 0, 0.068], [0.007, 0.096, 0.0065], wCol, wCol);
                obj.drawCrispBox(obj.CarRoot, [px, 0, 0.110], [0.007, 0.096, 0.0065], wCol, wCol);
            end

            %% Clean Ventilated Mid Deck and Top Deck (Evenly Spaced Crisp Slats)
            ribXs = linspace(-0.027, 0.119, 10);
            for rx = ribXs
                obj.drawCrispBox(obj.CarRoot, [rx, 0, 0.068], [0.008, 0.096, 0.005], wSub, wSub);
                obj.drawCrispBox(obj.CarRoot, [rx, 0, 0.110], [0.009, 0.096, 0.005], wCol, wCol);
            end

            %% Front Camera Mast, Green Camera PCB, and Blue Ultrasonic Sensor
            obj.drawCrispBox(obj.CarRoot, [0.260, -0.014, 0.092], [0.006, 0.006, 0.074], wCol, wCol);
            obj.drawCrispBox(obj.CarRoot, [0.260, +0.014, 0.092], [0.006, 0.006, 0.074], wCol, wCol);
            obj.drawCrispBox(obj.CarRoot, [0.268, 0.000, 0.116], [0.006, 0.036, 0.032], [0.12, 0.60, 0.24], [0.06, 0.35, 0.12]);
            obj.drawCrispBox(obj.CarRoot, [0.276, 0.000, 0.116], [0.007, 0.014, 0.014], darkCol, darkCol);
            obj.drawCrispBox(obj.CarRoot, [0.268, 0.000, 0.078], [0.006, 0.048, 0.022], [0.08, 0.36, 0.84], [0.04, 0.20, 0.50]);
            obj.drawCylinderX(obj.CarRoot, 0.272, +0.013, 0.078, 0.007, 0.010, silvCol);
            obj.drawCylinderX(obj.CarRoot, 0.272, -0.013, 0.078, 0.007, 0.010, silvCol);

            %% Articulated 4-Wheel Kinematic Hierarchy (Rear Spin + Front Ackermann Steer & Spin)
            halfT = obj.TrackWidth / 2;
            R     = obj.WheelRadius;
            wb    = obj.Wheelbase;

            rlMount = hgtransform('Parent', obj.CarRoot, 'Matrix', makehgtform('translate', [0, +halfT, R]));
            rrMount = hgtransform('Parent', obj.CarRoot, 'Matrix', makehgtform('translate', [0, -halfT, R]));
            obj.WheelRL = hgtransform('Parent', rlMount);
            obj.WheelRR = hgtransform('Parent', rrMount);

            obj.SteerFL = hgtransform('Parent', obj.CarRoot, 'Matrix', makehgtform('translate', [wb, +halfT, R]));
            obj.SteerFR = hgtransform('Parent', obj.CarRoot, 'Matrix', makehgtform('translate', [wb, -halfT, R]));
            obj.WheelFL = hgtransform('Parent', obj.SteerFL);
            obj.WheelFR = hgtransform('Parent', obj.SteerFR);

            obj.buildRCWheel(obj.WheelRL, R, 0.032);
            obj.buildRCWheel(obj.WheelRR, R, 0.032);
            obj.buildRCWheel(obj.WheelFL, R, 0.032);
            obj.buildRCWheel(obj.WheelFR, R, 0.032);
        end

        function buildRCWheel(~, parentHgt, R, W)
            %% Outer Black Rubber Tire
            nTheta = 28;
            ang = linspace(0, 2 * pi, nTheta + 1);
            xc  = R * cos(ang);
            zc  = R * sin(ang);
            X   = [xc; xc];
            Z   = [zc; zc];
            Y   = [-W / 2 * ones(1, nTheta + 1); W / 2 * ones(1, nTheta + 1)];
            surface(X, Y, Z, 'Parent', parentHgt, ...
                'FaceColor', [0.13, 0.13, 0.15], 'EdgeColor', 'none', ...
                'AmbientStrength', 0.45, 'DiffuseStrength', 0.65, 'SpecularStrength', 0.15);

            %% Two Opposite Tread Marker Bars (Alias-Free Forward Rotation)
            lugAngs = [0, pi];
            for idx = 1:numel(lugAngs)
                a = lugAngs(idx);
                rOut = R * 1.028;
                da = 0.14;
                xl = [rOut * cos(a - da), rOut * cos(a + da), rOut * cos(a + da), rOut * cos(a - da)];
                zl = [rOut * sin(a - da), rOut * sin(a + da), rOut * sin(a + da), rOut * sin(a - da)];
                if idx == 1
                    barCol = [0.42, 0.45, 0.50];
                else
                    barCol = [0.24, 0.25, 0.28];
                end
                patch('Parent', parentHgt, ...
                    'XData', xl, ...
                    'YData', [-W * 0.46, -W * 0.46, W * 0.46, W * 0.46], ...
                    'ZData', zl, ...
                    'FaceColor', barCol, 'EdgeColor', 'none');
            end

            %% Sidewalls, Metallic Royal-Blue Rim, 5 Spokes, and Silver Hub (Clean Z Separation)
            rRim = R * 0.64;
            rHub = R * 0.18;
            for side = [-1, 1]
                ySide = side * (W / 2);
                patch('Parent', parentHgt, ...
                    'XData', R * cos(ang), 'YData', ySide * ones(size(ang)), 'ZData', R * sin(ang), ...
                    'FaceColor', [0.16, 0.16, 0.18], 'EdgeColor', 'none');
                patch('Parent', parentHgt, ...
                    'XData', rRim * cos(ang), 'YData', (ySide + side * 0.0020) * ones(size(ang)), 'ZData', rRim * sin(ang), ...
                    'FaceColor', [0.06, 0.38, 0.88], 'EdgeColor', 'none', ...
                    'AmbientStrength', 0.4, 'DiffuseStrength', 0.8, 'SpecularStrength', 0.85);

                for s = 0:4
                    sa = s * (2 * pi / 5);
                    ds = 0.14;
                    xs = [rHub * cos(sa - ds), rRim * cos(sa - ds), rRim * cos(sa + ds), rHub * cos(sa + ds)];
                    zs = [rHub * sin(sa - ds), rRim * sin(sa - ds), rRim * sin(sa + ds), rHub * sin(sa + ds)];
                    if s == 0
                        spokeCol = [0.68, 0.86, 1.00];
                    else
                        spokeCol = [0.03, 0.18, 0.45];
                    end
                    patch('Parent', parentHgt, ...
                        'XData', xs, 'YData', (ySide + side * 0.0038) * ones(1, 4), 'ZData', zs, ...
                        'FaceColor', spokeCol, 'EdgeColor', 'none');
                end

                patch('Parent', parentHgt, ...
                    'XData', rHub * cos(ang), 'YData', (ySide + side * 0.0055) * ones(size(ang)), 'ZData', rHub * sin(ang), ...
                    'FaceColor', [0.82, 0.84, 0.88], 'EdgeColor', 'none', 'SpecularStrength', 0.9);
            end
        end

        function drawCrispBox(~, parentHgt, center, sz, faceCol, ~)
            cx = center(1); cy = center(2); cz = center(3);
            hx = sz(1) / 2; hy = sz(2) / 2; hz = sz(3) / 2;
            V = [cx - hx, cy - hy, cz - hz;
                 cx + hx, cy - hy, cz - hz;
                 cx + hx, cy + hy, cz - hz;
                 cx - hx, cy + hy, cz - hz;
                 cx - hx, cy - hy, cz + hz;
                 cx + hx, cy - hy, cz + hz;
                 cx + hx, cy + hy, cz + hz;
                 cx - hx, cy + hy, cz + hz];
            F = [1, 2, 3, 4; 5, 6, 7, 8; 1, 2, 6, 5; 2, 3, 7, 6; 3, 4, 8, 7; 4, 1, 5, 8];
            patch('Parent', parentHgt, 'Vertices', V, 'Faces', F, ...
                'FaceColor', faceCol, 'EdgeColor', 'none', ...
                'FaceLighting', 'flat', ...
                'AmbientStrength', 0.65, 'DiffuseStrength', 0.55, 'SpecularStrength', 0.0);
        end

        function drawCylinderYSeg(~, parentHgt, cx, cz, r, y0, y1, col)
            ang = linspace(0, 2 * pi, 20);
            X = [cx + r * cos(ang); cx + r * cos(ang)];
            Z = [cz + r * sin(ang); cz + r * sin(ang)];
            Y = [y0 * ones(size(ang)); y1 * ones(size(ang))];
            surface(X, Y, Z, 'Parent', parentHgt, 'FaceColor', col, 'EdgeColor', 'none', 'SpecularStrength', 0.6);
            patch('Parent', parentHgt, 'XData', cx + r * cos(ang), 'YData', y0 * ones(size(ang)), 'ZData', cz + r * sin(ang), ...
                'FaceColor', col * 0.85, 'EdgeColor', 'none');
            patch('Parent', parentHgt, 'XData', cx + r * cos(ang), 'YData', y1 * ones(size(ang)), 'ZData', cz + r * sin(ang), ...
                'FaceColor', col * 0.85, 'EdgeColor', 'none');
        end

        function drawCylinderX(~, parentHgt, x0, cy, cz, r, len, col)
            ang = linspace(0, 2 * pi, 18);
            Y = [cy + r * cos(ang); cy + r * cos(ang)];
            Z = [cz + r * sin(ang); cz + r * sin(ang)];
            X = [x0 * ones(size(ang)); (x0 + len) * ones(size(ang))];
            surface(X, Y, Z, 'Parent', parentHgt, 'FaceColor', col, 'EdgeColor', 'none', 'SpecularStrength', 0.8);
            patch('Parent', parentHgt, ...
                'XData', (x0 + len) * ones(size(ang)), 'YData', cy + r * cos(ang), 'ZData', cz + r * sin(ang), ...
                'FaceColor', col * 0.85, 'EdgeColor', 'none');
        end

        function updateTransforms(obj, x, y, yawRad)
            %% Move Chassis Root
            set(obj.CarRoot, 'Matrix', makehgtform('translate', [x, y, 0], 'zrotate', yawRad));

            %% Compute Exact Ackermann Left & Right Front Steering Angles
            psi = obj.SteerAngle;
            if abs(psi) > 1e-4
                Rturn  = obj.Wheelbase / tan(psi);
                deltaL = atan(obj.Wheelbase / (Rturn - obj.TrackWidth / 2));
                deltaR = atan(obj.Wheelbase / (Rturn + obj.TrackWidth / 2));
            else
                deltaL = 0;
                deltaR = 0;
            end

            halfT = obj.TrackWidth / 2;
            wb    = obj.Wheelbase;
            R     = obj.WheelRadius;

            set(obj.SteerFL, 'Matrix', makehgtform('translate', [wb, +halfT, R], 'zrotate', deltaL));
            set(obj.SteerFR, 'Matrix', makehgtform('translate', [wb, -halfT, R], 'zrotate', deltaR));

            spinM = makehgtform('yrotate', obj.WheelAngle);
            set(obj.WheelRL, 'Matrix', spinM);
            set(obj.WheelRR, 'Matrix', spinM);
            set(obj.WheelFL, 'Matrix', spinM);
            set(obj.WheelFR, 'Matrix', spinM);

            %% Update Smooth 3/4 Rear-Side Chase Camera Behind Car
            cYaw = cos(yawRad);
            sYaw = sin(yawRad);
            camX = x - 0.72 * cYaw + 0.24 * sYaw;
            camY = y - 0.72 * sYaw - 0.24 * cYaw;
            camZ = 0.34;
            tgtX = x + 0.50 * cYaw;
            tgtY = y + 0.50 * sYaw;
            tgtZ = 0.08;

            campos(obj.AxHandle, [camX, camY, camZ]);
            camtarget(obj.AxHandle, [tgtX, tgtY, tgtZ]);
            camup(obj.AxHandle, [0, 0, 1]);
        end
    end

    methods (Static, Access = protected)
        function simMode = getSimulateUsingImpl
            simMode = 'Interpreted execution';
        end
    end
end
