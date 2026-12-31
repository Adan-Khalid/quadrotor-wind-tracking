classdef TestMetrics < matlab.unittest.TestCase
    %TESTMETRICS  Scores and intervals against values worked out by hand.

    methods (TestClassSetup)

        function setup(~)
            root = fileparts(fileparts(mfilename('fullpath')));
            addpath(fullfile(root, 'src'));
        end

    end

    methods (Test)

        function scoreUsesItsOwnTimeWindows(tc)
            log = still_log(10, 1);
            % 9 m before scoring starts, 3 m and 4 m in the gust window, 5 m after it.
            log.p(1, 1) = 9;
            log.p(1, 5) = 3;
            log.p(2, 6) = -4;
            log.p(3, 10) = 5;
            log.sat([1, 5, 6]) = true;
            log.clip(6) = true;
            log.fCmd(3, 6) = 2.5;
            s = quadwind.metrics.score(log, 2, [4, 7]);
            tc.verifyEqual(s.worstGust, 4, 'AbsTol', 1e-12);
            tc.verifyEqual(s.maxError, 5, 'AbsTol', 1e-12);
            tc.verifyEqual(s.rmse, sqrt((9 + 16 + 25) / 8), 'AbsTol', 1e-12);
            tc.verifyEqual(s.satShare, 2 / 8, 'AbsTol', 1e-12);
            tc.verifyEqual(s.clipShare, 1 / 8, 'AbsTol', 1e-12);
            tc.verifyEqual(s.peakShare, 1.25, 'AbsTol', 1e-12);
        end

        function pairedIntervalOfEqualDifferencesIsAPoint(tc)
            [m, lo, hi, n] = quadwind.metrics.paired_ci([0.2; 0.2; NaN; 0.2], 500, 1);
            tc.verifyEqual([m, lo, hi], [0.2, 0.2, 0.2], 'AbsTol', 1e-12);
            tc.verifyEqual(n, 3);
        end

        function pairedIntervalHasTheWidthOfTheStandardError(tc)
            % Differences 1 to 100: the standard error of the mean is s / sqrt(n), and a
            % bootstrap interval of the mean is close to mean +/- 1.96 of it.
            d = (1:100)';
            [m, lo, hi] = quadwind.metrics.paired_ci(d, 10000, 1);
            half = 1.96 * std(d, 1) / 10;
            tc.verifyEqual(m, 50.5, 'AbsTol', 1e-12);
            tc.verifyEqual([lo, hi], m + half * [-1, 1], 'AbsTol', 0.05 * 2 * half);
        end

        function wilsonIntervalMatchesKnownValues(tc)
            [lo, hi] = quadwind.metrics.share_ci(5, 10);
            tc.verifyEqual([lo, hi], [0.236593, 0.763407], 'AbsTol', 1e-6);
            [lo, hi] = quadwind.metrics.share_ci(0, 300);
            tc.verifyEqual([lo, hi], [0, 0.012643], 'AbsTol', 1e-6);
        end

        function flightMarksLimitsAndCutsAndFreezesTheIntegral(tc)
            % A stand-in controller sends five known commands: hover, one motor asked for
            % 1.2 of its limit, one exactly at the limit, hover, one asked for less than 0.
            C = quadwind.util.config();
            V = quadwind.vehicle.params(C.vehicle, 0.5);
            cfg = C.trajectory;
            cfg.half_length_x_m = 0;
            cfg.half_width_y_m = 0;
            Ts = 0.01;
            R = quadwind.traj.reference(cfg, V, (0:6) * Ts);
            R.p(:, 1) = R.p(:, 1) + [0.3; 0; -0.2];
            f = repmat(V.m * V.g / 4, 4, 5);
            f(2, 2) = 1.2 * V.fMax;
            f(3, 3) = V.fMax;
            f(1, 5) = -0.1 * V.fMax;
            seen = containers.Map('KeyType', 'double', 'ValueType', 'any');
            c = struct('init', struct('z', zeros(3, 1)), 'horizon', 1, ...
                'step', @(cs, ~, ~, k) scripted_step(cs, k, f, seen));
            log = quadwind.sim.fly(c, V, R, [], 'steps', 5);
            tc.verifyEqual(log.sat, logical([0, 1, 1, 0, 1]));
            tc.verifyEqual(log.clip, logical([0, 1, 0, 0, 1]));
            tc.verifyEqual(log.fOut(2, 2), V.fMax, 'AbsTol', 1e-12);
            tc.verifyEqual(log.fOut(1, 5), 0, 'AbsTol', 1e-12);
            tc.verifyEqual(seen(3), seen(2), 'at a limit the integral must not move');
            tc.verifyEqual(seen(4), seen(3), 'at a limit the integral must not move');
            tc.verifyEqual(seen(5), seen(4) + Ts * (log.p(:, 4) - R.p(:, 4)), 'AbsTol', 1e-12);
            tc.verifyGreaterThan(norm(seen(5)), 1e-3);
        end

    end
end

function [f, cs, info] = scripted_step(cs, k, commands, seen)
    %SCRIPTED_STEP  Sends column k of commands and notes the integral it was given.
    seen(k) = cs.z; %#ok<NASGU>  a handle: the caller sees the entry
    f = commands(:, k);
    info = struct('qp', false);
end

function log = still_log(n, dt)
    %STILL_LOG  A flight log of n steps that sits exactly on its reference.
    log = struct('t', (0:n - 1) * dt, 'p', zeros(3, n), 'pRef', zeros(3, n), ...
        'fCmd', ones(4, n), 'fMax', 2, 'steps', n, 'diverged', false, ...
        'compute', ones(1, n) * 1e-5);
    log.sat = false(1, n);
    log.clip = false(1, n);
    log.qp = false(1, n);
    log.qpFail = false(1, n);
end
