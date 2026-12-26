classdef HybridMarkovMCL < matlab.System
    %% Hybrid Markov Particle Filter (Merged amr_ws localization_logic.py + Report MCL)

    properties (Nontunable)
        NumParticles = 300;
        SampleTime   = 0.05;
    end

    properties (Access = private)
        Particles
        Weights
        RawOdom
        LaneWidth
        NumLanes
        ObsPositions
        ObsHalfLen
        SensorMountX
        UseUsLandmark
        RngStream
    end

    methods (Access = protected)
        function setupImpl(obj)
            cfg = evalin('base', 'trackConfig');
            obj.LaneWidth     = cfg.laneWidth;
            obj.NumLanes      = cfg.numLanes;
            obj.ObsPositions  = cfg.obsPositions;
            obj.ObsHalfLen    = cfg.obsSize(1) / 2;
            obj.SensorMountX  = 0.28;
            obj.UseUsLandmark = cfg.useUltrasonicLandmark;
            obj.RngStream     = RandStream('mt19937ar', 'Seed', 42);

            x0 = cfg.initPose(1);
            y0 = cfg.initPose(2);
            t0 = cfg.initPose(3);

            N = obj.NumParticles;
            obj.Particles = [ ...
                x0 + 0.05 * randn(obj.RngStream, N, 1), ...
                y0 + 0.03 * randn(obj.RngStream, N, 1), ...
                t0 + 0.05 * randn(obj.RngStream, N, 1)];
            obj.Weights = ones(N, 1) / N;
            obj.RawOdom = [x0; y0; t0];
        end

        function [mclPose, rawOdomPose, stdX] = stepImpl(obj, odomVel, imuGyroZ, activeLatErr, activeHeadErr, targetLane, ultDist)
            dt = obj.SampleTime;
            N  = obj.NumParticles;

            vxTrue = double(odomVel(1));
            wzTrue = double(imuGyroZ(1));

            %% Realistic Floor Slip & Mild Gyro Bias (With Stationary ZUPT from odometry_logic.py)
            if abs(vxTrue) < 1e-3
                vSlip  = 0.0;
                wDrift = 0.0;
            else
                vSlip  = vxTrue * (1.0 - 0.035);
                wDrift = wzTrue + 0.012;
            end

            %% Pure Dead-Reckoning Odometry Baseline (Midpoint Runge-Kutta)
            dsRaw  = vSlip * dt;
            dThRaw = wDrift * dt;
            midRaw = obj.RawOdom(3) + 0.5 * dThRaw;
            obj.RawOdom(1) = obj.RawOdom(1) + dsRaw * cos(midRaw);
            obj.RawOdom(2) = obj.RawOdom(2) + dsRaw * sin(midRaw);
            obj.RawOdom(3) = atan2(sin(obj.RawOdom(3) + dThRaw), cos(obj.RawOdom(3) + dThRaw));
            rawOdomPose = obj.RawOdom;

            %% Step 1: Rate-Independent Prediction Update (amr_ws localization_logic.py)
            if abs(dsRaw) >= 1e-6 || abs(dThRaw) >= 1e-6
                sigDs = max(0.002, 0.05 * sqrt(abs(dsRaw)));
                sigTh = max(0.002, hypot(0.02 * sqrt(abs(dThRaw)), 0.01 * sqrt(abs(dsRaw))));
                dsP   = dsRaw  + sigDs * randn(obj.RngStream, N, 1);
                dThP  = dThRaw + sigTh * randn(obj.RngStream, N, 1);
                midP  = obj.Particles(:, 3) + 0.5 * dThP;
                obj.Particles(:, 1) = obj.Particles(:, 1) + dsP .* cos(midP);
                obj.Particles(:, 2) = obj.Particles(:, 2) + dsP .* sin(midP);
                obj.Particles(:, 3) = atan2(sin(obj.Particles(:, 3) + dThP), cos(obj.Particles(:, 3) + dThP));
            end

            %% Step 2: Glitch-Resistant Camera Update (0.02 Floor from amr_ws)
            if obj.NumLanes == 2
                if targetLane == 1
                    laneCenterY = +obj.LaneWidth / 2;
                else
                    laneCenterY = -obj.LaneWidth / 2;
                end
            else
                laneCenterY = 0.0;
            end

            latVal  = double(activeLatErr(1));
            headVal = double(activeHeadErr(1));
            if ~isnan(latVal) && ~isnan(headVal) && abs(latVal) < 0.6
                yMeas     = laneCenterY - latVal;
                thetaMeas = -deg2rad(headVal);
                errY      = obj.Particles(:, 2) - yMeas;
                errTh     = atan2(sin(obj.Particles(:, 3) - thetaMeas), cos(obj.Particles(:, 3) - thetaMeas));
                likeY     = 0.02 + 0.98 * exp(-0.5 * (errY / 0.020).^2);
                likeTh    = 0.02 + 0.98 * exp(-0.5 * (errTh / 0.050).^2);
                obj.Weights = obj.Weights .* likeY .* likeTh;
            end

            %% Step 3: Optional Ultrasonic Longitudinal Reset (Report Section 5 & 6)
            dUs = double(ultDist(1));
            if obj.UseUsLandmark && dUs > 0.05 && dUs < 2.20 && ~isempty(obj.ObsPositions)
                wNorm = obj.Weights / max(sum(obj.Weights), 1e-30);
                meanX = sum(wNorm .* obj.Particles(:, 1));
                meanY = sum(wNorm .* obj.Particles(:, 2));
                bestIdx = 0;
                bestDx  = 1e9;
                for i = 1:size(obj.ObsPositions, 1)
                    ox = obj.ObsPositions(i, 1);
                    oy = obj.ObsPositions(i, 2);
                    dx = ox - meanX;
                    if abs(oy - meanY) < 0.25 && dx > 0.15 && dx < 2.80 && dx < bestDx
                        bestDx  = dx;
                        bestIdx = i;
                    end
                end
                if bestIdx > 0
                    xObs   = obj.ObsPositions(bestIdx, 1);
                    xMeas  = xObs - obj.ObsHalfLen - obj.SensorMountX - dUs;
                    errX   = obj.Particles(:, 1) - xMeas;
                    likeX  = 0.02 + 0.98 * exp(-0.5 * (errX / 0.075).^2);
                    obj.Weights = obj.Weights .* likeX;
                end
            end

            %% Normalize Posterior Weights
            wSum = sum(obj.Weights);
            if ~isfinite(wSum) || wSum <= 1e-30
                obj.Weights = ones(N, 1) / N;
            else
                obj.Weights = obj.Weights / wSum;
            end

            %% Weighted Mean Pose Estimate & Belief Uncertainty
            estX  = sum(obj.Weights .* obj.Particles(:, 1));
            estY  = sum(obj.Weights .* obj.Particles(:, 2));
            estTh = atan2(sum(obj.Weights .* sin(obj.Particles(:, 3))), ...
                          sum(obj.Weights .* cos(obj.Particles(:, 3))));
            stdX  = sqrt(sum(obj.Weights .* (obj.Particles(:, 1) - estX).^2));
            mclPose = [estX; estY; estTh];

            %% Low-Variance Systematic Resampling + Roughening Jitter (amr_ws)
            nEff = 1.0 / max(sum(obj.Weights.^2), 1e-30);
            if nEff < 0.5 * N
                cdf = cumsum(obj.Weights);
                cdf(end) = 1.0;
                u0 = rand(obj.RngStream) / N;
                u  = u0 + (0:N-1)' / N;
                idx = zeros(N, 1);
                j = 1;
                for i = 1:N
                    while u(i) > cdf(j) && j < N
                        j = j + 1;
                    end
                    idx(i) = j;
                end
                obj.Particles = obj.Particles(idx, :);
                obj.Particles(:, 1) = obj.Particles(:, 1) + 0.005 * randn(obj.RngStream, N, 1);
                obj.Particles(:, 2) = obj.Particles(:, 2) + 0.003 * randn(obj.RngStream, N, 1);
                obj.Particles(:, 3) = atan2(sin(obj.Particles(:, 3) + 0.005 * randn(obj.RngStream, N, 1)), ...
                                            cos(obj.Particles(:, 3) + 0.005 * randn(obj.RngStream, N, 1)));
                obj.Weights = ones(N, 1) / N;
            end
        end

        function num = getNumInputsImpl(~)
            num = 6;
        end

        function num = getNumOutputsImpl(~)
            num = 3;
        end

        function [s1, s2, s3] = getOutputSizeImpl(~)
            s1 = [3, 1]; s2 = [3, 1]; s3 = [1, 1];
        end

        function [d1, d2, d3] = getOutputDataTypeImpl(~)
            d1 = 'double'; d2 = 'double'; d3 = 'double';
        end

        function [c1, c2, c3] = isOutputComplexImpl(~)
            c1 = false; c2 = false; c3 = false;
        end

        function [f1, f2, f3] = isOutputFixedSizeImpl(~)
            f1 = true; f2 = true; f3 = true;
        end

        function [n1, n2, n3, n4, n5, n6] = getInputNamesImpl(~)
            n1 = 'OdomVel'; n2 = 'IMUGyroZ'; n3 = 'ActiveLatErr';
            n4 = 'ActiveHeadErr'; n5 = 'TargetLane'; n6 = 'UltDist';
        end

        function [o1, o2, o3] = getOutputNamesImpl(~)
            o1 = 'MCL_Pose'; o2 = 'RawOdom_Pose'; o3 = 'Belief_StdX';
        end
    end

    methods (Static, Access = protected)
        function simMode = getSimulateUsingImpl
            simMode = 'Interpreted execution';
        end
    end
end
