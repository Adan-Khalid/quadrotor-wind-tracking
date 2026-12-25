classdef TestRiccati < matlab.unittest.TestCase
    %TESTRICCATI  Own Riccati solvers against the textbook case and closed forms.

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

        function textbookExample79VerticalGain(tc)
            % Astrom and Murray, Feedback Systems (2nd ed.), Example 7.9: vectored thrust
            % aircraft, m = 4, J = 0.0475, r = 0.25, g = 9.8, c = 0.05, Q = I, R = rho I,
            % rho = 1. State (x, y, theta, x', y', theta'), input (F1, F2) about hover.
            % The vertical channel is a damped double integrator with a closed-form gain.
            m = 4;
            J = 0.0475;
            r = 0.25;
            g = 9.8;
            c = 0.05;
            A = [zeros(3), eye(3); 0, 0, -g, -c / m, 0, 0; 0, 0, 0, 0, -c / m, 0; zeros(1, 6)];
            B = [zeros(3, 2); 1 / m, 0; 0, 1 / m; r / J, 0];
            [S, K] = quadwind.ctrl.care(A, B, eye(6), eye(2));
            a = c / m;
            b = 1 / m;
            closedForm = [1, (-a + sqrt(a^2 + b^2 * (2 / b + 1))) / b];
            tc.verifyEqual(K(2, [2, 5]), closedForm, 'RelTol', 1e-9);
            tc.verifyLessThan(max(abs(K(2, [1, 3, 4, 6]))), 1e-9);
            tc.verifyLessThan(max(abs(K(1, [2, 5]))), 1e-9);
            residual = A' * S + S * A - S * (B * B') * S + eye(6);
            tc.verifyLessThan(norm(residual) / norm(S), 1e-9);
        end

        function altitudeAndYawGainsMatchClosedForm(tc)
            % At hover this vehicle's altitude and yaw channels are double integrators.
            V = tc.V;
            D = quadwind.ctrl.design_lqr(V, tc.C.control);
            [~, K] = quadwind.ctrl.care(D.A(1:12, 1:12), D.B(1:12, :), D.Q(1:12, 1:12), D.R);
            q = diag(D.Q);
            r = diag(D.R);
            alt = [sqrt(q(3) / r(1)), sqrt(q(6) / r(1) + 2 * V.m * sqrt(q(3) / r(1)))];
            yaw = [sqrt(q(9) / r(4)), sqrt(q(12) / r(4) + 2 * V.J(3, 3) * sqrt(q(9) / r(4)))];
            tc.verifyEqual(K(1, [3, 6]), alt, 'RelTol', 1e-9);
            tc.verifyEqual(K(4, [9, 12]), yaw, 'RelTol', 1e-9);
        end

        function discreteTendsToContinuous(tc)
            D = quadwind.ctrl.design_lqr(tc.V, tc.C.control);
            [~, Kc] = quadwind.ctrl.care(D.A, D.B, D.Q, D.R);
            Ts = 1e-4;
            [Ad, Bd] = quadwind.ctrl.c2d_zoh(D.A, D.B, Ts);
            [~, Kd] = quadwind.ctrl.dare(Ad, Bd, D.Q * Ts, D.R * Ts);
            tc.verifyLessThan(norm(Kd - Kc) / norm(Kc), 1e-3);
        end

        function discreteSolutionSatisfiesItsEquation(tc)
            D = quadwind.ctrl.design_lqr(tc.V, tc.C.control);
            S = D.S;
            A = D.Ad;
            B = D.Bd;
            rhs = A' * S * A - A' * S * B * ((D.R + B' * S * B) \ (B' * S * A)) + D.Q;
            tc.verifyLessThan(norm(rhs - S) / norm(S), 1e-9);
            tc.verifyLessThan(max(abs(eig(A - B * D.K))), 1);
        end

        function motorInputDesignIsTheSameController(tc)
            D = quadwind.ctrl.design_lqr(tc.V, tc.C.control);
            [Sf, Kf] = quadwind.ctrl.dare(D.Ad, D.Bdf, D.Q, D.Rf);
            tc.verifyEqual(Kf, D.Kf, 'AbsTol', 1e-8 * norm(D.Kf));
            tc.verifyEqual(Sf, D.S, 'AbsTol', 1e-8 * norm(D.S));
        end

    end
end
