classdef TestControllers < matlab.unittest.TestCase
    %TESTCONTROLLERS  PID poles, MPC against LQR, bounds, and recovery to hover.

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

        function pidPolesAreWherePlaced(tc)
            c = tc.C.control.pid;
            D = quadwind.ctrl.design_pid(tc.V, tc.C.control);
            wp = c.position_natural_frequency_rad_per_s;
            zp = c.position_damping;
            wi = c.position_integral_fraction * wp;
            want = sort(roots(conv([1, 2 * zp * wp, wp^2], [1, wi])));
            got = sort(roots([1, D.kd, D.kp, D.ki]));
            tc.verifyEqual(got, want, 'AbsTol', 1e-9);
            s = roots([1, D.kRate(1), D.kRate(1) * D.kAtt(1)]);
            tc.verifyEqual(abs(s), c.attitude_natural_frequency_rad_per_s * [1; 1], ...
                'RelTol', 1e-12);
            tc.verifyEqual(-real(s) ./ abs(s), c.attitude_damping * [1; 1], 'RelTol', 1e-12);
        end

        function desaturationKeepsPriorities(tc)
            V = tc.V;
            f = V.fHover * ones(4, 1) + [0.3; -0.2; 0.1; -0.2];
            tc.verifyEqual(quadwind.ctrl.desaturate(f, V), f);
            % Hover thrust, a roll and pitch torque that fits, a yaw torque that does not:
            % roll and pitch must survive exactly, yaw is cut.
            u = [V.m * V.g; 0.3; -0.2; 1.0];
            [g, s] = quadwind.ctrl.desaturate(V.Ainv * u, V);
            ug = V.A * g;
            tc.verifyEqual(ug(2:3), u(2:3), 'AbsTol', 1e-12);
            tc.verifyLessThan(s(2), 1);
            tc.verifyEqual(s(1), 1);
            % Anything at all ends inside the motor range.
            stream = RandStream('mt19937ar', 'Seed', 5);
            for k = 1:200
                g = quadwind.ctrl.desaturate(V.fMax * (3 * rand(stream, 4, 1) - 1), V);
                tc.verifyGreaterThanOrEqual(g, 0);
                tc.verifyLessThanOrEqual(g, V.fMax);
            end
        end

        function mpcEqualsLqrWhenNoBoundIsActive(tc)
            L = quadwind.ctrl.design_lqr(tc.V, tc.C.control);
            M = quadwind.ctrl.design_mpc(L, tc.C.control.mpc.horizon_steps);
            stream = RandStream('mt19937ar', 'Seed', 3);
            for trial = 1:5
                e = 1e-2 * randn(stream, 15, 1);
                U = M.Kunc * e;
                tc.verifyEqual(U(1:4), -L.Kf * e, 'AbsTol', 1e-8 * max(1, norm(L.Kf * e)));
            end
        end

        function mpcKeepsEveryMotorInsideItsRange(tc)
            tc.assumeEqual(exist('quadprog', 'file'), 2, 'needs the Optimization Toolbox');
            V = tc.V;
            c = quadwind.ctrl.make('mpc', V, tc.C.control);
            R = quadwind.traj.reference(tc.C.trajectory, V, 5 + (0:40) * 0.01);
            x = [R.p(:, 1) + [2; -2; 1]; R.v(:, 1); 1; 0; 0; 0; zeros(3, 1); ...
                V.omegaHover * ones(4, 1)];
            [f, ~, info] = c.step(c.init, x, R, 1);
            tc.verifyTrue(info.qp);
            tc.verifyGreaterThan(info.exitflag, 0);
            tc.verifyGreaterThanOrEqual(f, -1e-6);
            tc.verifyLessThanOrEqual(f, V.fMax + 1e-6);
        end

        function everyControllerRecoversToHover(tc)
            % Hover reference (no figure of eight), start 0.3 m east and 0.2 m low: all
            % three must come back within 5 cm in 6 s without leaving the path. (The PID's
            % integral pole at 0.5 rad/s alone leaves about 4 cm after 4 s.)
            if exist('quadprog', 'file') ~= 2
                names = {'pid', 'lqr'};
            else
                names = {'pid', 'lqr', 'mpc'};
            end
            V = tc.V;
            cfg = tc.C.trajectory;
            cfg.half_length_x_m = 0;
            cfg.half_width_y_m = 0;
            Ts = 1 / tc.C.control.control_rate_hz;
            n = 600;
            R = quadwind.traj.reference(cfg, V, (0:n + 25) * Ts);
            for i = 1:numel(names)
                c = quadwind.ctrl.make(names{i}, V, tc.C.control);
                start = R;
                start.p(:, 1) = R.p(:, 1) + [0.3; 0; -0.2];
                log = quadwind.sim.fly(c, V, start, [], 'steps', n);
                tc.verifyFalse(log.diverged, names{i});
                tc.verifyLessThan(norm(log.p(:, end) - R.p(:, n)), 0.05, names{i});
            end
        end

    end
end
