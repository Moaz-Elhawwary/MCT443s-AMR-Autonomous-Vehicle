classdef HybridUltrasonicBlock < matlab.System
    %% Official MATLAB ultrasonicDetectionGenerator with ROS 2 3-Sample Median Filter

    properties (Access = private)
        UltGen
        HistBuf
    end

    methods (Access = protected)
        function setupImpl(obj)
            profiles = evalin('base', 'ultProfiles');
            obj.UltGen = ultrasonicDetectionGenerator( ...
                'SensorIndex', 2, ...
                'MountingLocation', [0.28, 0, 0.14], ...
                'MountingAngles', [0, 0, 0], ...
                'FieldOfView', [15, 10], ...
                'DetectionRange', [0.03, 0.06, 3.00], ...
                'UpdateRate', 20, ...
                'Profiles', profiles);
            obj.HistBuf = [5.0, 5.0, 5.0];
        end

        function [numDets, medDist] = stepImpl(obj, actorsBus, simTime)
            rawDist = 5.0;
            nA = double(actorsBus.NumActors);

            if nA > 0
                tgts = repmat(struct( ...
                    'ActorID', 0, ...
                    'Position', [0, 0, 0], 'Velocity', [0, 0, 0], ...
                    'Roll', 0, 'Pitch', 0, 'Yaw', 0, ...
                    'AngularVelocity', [0, 0, 0]), nA, 1);
                for k = 1:nA
                    a = actorsBus.Actors(k);
                    tgts(k).ActorID         = double(a.ActorID);
                    tgts(k).Position        = double(a.Position(:))';
                    tgts(k).Velocity        = double(a.Velocity(:))';
                    tgts(k).Roll            = double(a.Roll);
                    tgts(k).Pitch           = double(a.Pitch);
                    tgts(k).Yaw             = double(a.Yaw);
                    tgts(k).AngularVelocity = double(a.AngularVelocity(:))';
                end
                [dets, ~] = obj.UltGen(tgts, double(simTime));
                if ~isempty(dets)
                    dMin = 5.0;
                    for i = 1:numel(dets)
                        m = double(dets{i}.Measurement(1));
                        if m > 0 && m < dMin
                            dMin = m;
                        end
                    end
                    rawDist = dMin;
                end
            end

            %% 3-Sample Median Filter (Synced with amr_ws ULTRASONIC_MEDIAN_SAMPLES = 3)
            obj.HistBuf = [obj.HistBuf(2:3), rawDist];
            medDist = median(obj.HistBuf);
            if medDist < 3.0
                numDets = 1.0;
            else
                numDets = 0.0;
            end
        end

        function num = getNumInputsImpl(~)
            num = 2;
        end

        function num = getNumOutputsImpl(~)
            num = 2;
        end

        function [s1, s2] = getOutputSizeImpl(~)
            s1 = [1, 1]; s2 = [1, 1];
        end

        function [d1, d2] = getOutputDataTypeImpl(~)
            d1 = 'double'; d2 = 'double';
        end

        function [c1, c2] = isOutputComplexImpl(~)
            c1 = false; c2 = false;
        end

        function [f1, f2] = isOutputFixedSizeImpl(~)
            f1 = true; f2 = true;
        end

        function [n1, n2] = getInputNamesImpl(~)
            n1 = 'Actors'; n2 = 'Time';
        end

        function [n1, n2] = getOutputNamesImpl(~)
            n1 = 'NumDets'; n2 = 'Range';
        end
    end

    methods (Static, Access = protected)
        function simMode = getSimulateUsingImpl
            simMode = 'Interpreted execution';
        end
    end
end
