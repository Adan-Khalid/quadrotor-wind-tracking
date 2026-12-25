classdef TestTrajectory < matlab.unittest.TestCase
    %TESTTRAJECTORY  Figure of eight derivatives and the flatness feedforward.

    properties
        C
        V
    end

    methods (TestClassSetup)

        function setup(tc)
            root = fileparts(fileparts(mfilename('fullpath')));
            addpath(fullfile(root, 'src'));
            tc.C = quadwind.util.config();
            tc.V = quadwind.vehicle.params(tc.C.vehicle, 0.5);
        end

    end

    methods (Test)

        function startsAtRest(tc)
            P = quadwind.traj.figure8(tc.C.trajectory, 0);
            tc.verifyLessThan(norm([P.v; P.a; P.j]), 1e-12);
        end

        function derivativesAgreeWithFiniteDifferences(tc)
            cfg = tc.C.trajectory;
            t = [1.0, 2.9, 3.1, 7.3];
            h = 1e-5;
            P = quadwind.traj.figure8(cfg, t);
            Pp = quadwind.traj.figure8(cfg, t + h);
            Pm = quadwind.traj.figure8(cfg, t - h);
            pairs = {'p', 'v'; 'v', 'a'; 'a', 'j'; 'j', 's'};
            for i = 1:size(pairs, 1)
                fd = (Pp.(pairs{i, 1}) - Pm.(pairs{i, 1})) / (2 * h);
                tc.verifyEqual(fd, P.(pairs{i, 2}), 'AbsTol', 1e-5 * max(1, ...
                    max(abs(P.(pairs{i, 2})), [], 'all')));
            end
        end

        function feedforwardAtRestIsHover(tc)
            V = tc.V;
            R = quadwind.traj.reference(tc.C.trajectory, V, 0);
            tc.verifyEqual(R.uff(1), V.m * V.g, 'RelTol', 1e-12);
            tc.verifyLessThan(norm([R.eta; R.w; R.uff(2:4)]), 1e-9);
            % The torque feedforward is a central difference of the body rates, so at
            % rest it leaves a residue near 1e-9 N per motor (seen in the first run).
            tc.verifyEqual(R.fff, V.fHover * ones(4, 1), 'AbsTol', 1e-8);
        end

        function stressRuleFindsTheTargetShare(tc)
            % The stress-case period makes the path alone need the target motor share,
            % and a faster lap needs a larger share.
            cfg = tc.C.trajectory;
            tEnd = cfg.ramp_s + cfg.laps * cfg.period_s;
            [p90, s90] = quadwind.traj.period_for_share(cfg, tc.V, 0.90, 0.01, tEnd);
            [p95, s95] = quadwind.traj.period_for_share(cfg, tc.V, 0.95, 0.01, tEnd);
            tc.verifyEqual([s90, s95], [0.90, 0.95], 'AbsTol', 2e-3);
            tc.verifyLessThan(p95, p90);
            tc.verifyLessThan(p90, cfg.period_s);
        end

        function feedforwardAloneFliesThePathBriefly(tc)
            % Open loop, the feedforward thrusts must keep the vehicle near the path for
            % 0.3 s (a wrong sign would throw it off at once).
            V = tc.V;
            Ts = 0.01;
            t = 4 + (0:30) * Ts;
            R = quadwind.traj.reference(tc.C.trajectory, V, t);
            x = [R.p(:, 1); R.v(:, 1); quadwind.vehicle.euler_to_quat(R.eta(:, 1)); ...
                R.w(:, 1); sqrt(R.fff(:, 1) / V.kf)];
            for k = 1:30
                for i = 1:10
                    x = quadwind.sim.plant_step(x, t(k) + (i - 1) * Ts / 10, Ts / 10, ...
                        sqrt(R.fff(:, k) / V.kf), [], V);
                end
            end
            tc.verifyLessThan(norm(x(1:3) - R.p(:, end)), 0.1);
        end

    end
end
