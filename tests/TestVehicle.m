classdef TestVehicle < matlab.unittest.TestCase
    %TESTVEHICLE  Rigid body, motors, allocation and the hand linearisation.

    properties
        V
    end

    methods (TestClassSetup)

        function setup(tc)
            root = fileparts(fileparts(mfilename('fullpath')));
            addpath(fullfile(root, 'src'));
            C = quadwind.util.config();
            tc.V = quadwind.vehicle.params(C.vehicle, 0.5);
        end

    end

    methods (Test)

        function hoverIsAnEquilibrium(tc)
            V = tc.V;
            om = V.omegaHover * ones(4, 1);
            x = [0; 0; 10; zeros(3, 1); 1; 0; 0; 0; zeros(3, 1); om];
            dx = quadwind.vehicle.deriv(x, om, zeros(3, 1), V);
            tc.verifyLessThan(norm(dx), 1e-10);
        end

        function allocationGivesThrustAndTorques(tc)
            V = tc.V;
            tc.verifyLessThan(norm(V.A * V.Ainv - eye(4)), 1e-12);
            f = [4; 5; 6; 7];
            om = sqrt(f / V.kf);
            x = [zeros(6, 1); 1; 0; 0; 0; zeros(3, 1); om];
            dx = quadwind.vehicle.deriv(x, om, zeros(3, 1), V);
            u = V.A * f;
            tc.verifyEqual(dx(6), u(1) / V.m - V.g, 'AbsTol', 1e-12);
            tc.verifyEqual(dx(11:13), V.Jinv * u(2:4), 'AbsTol', 1e-10);
        end

        function torqueFreeBodyKeepsEnergyAndMomentum(tc)
            % No rotor turning: only gravity acts, so rotational energy and the world
            % angular momentum must stay constant. Also compared with ode45.
            V = tc.V;
            q0 = [0.9; 0.1; -0.3; 0.2];
            q0 = q0 / norm(q0);
            x = [zeros(6, 1); q0; 1; -2; 3; zeros(4, 1)];
            x0 = x;
            h = 1e-3;
            for k = 1:2000
                x = quadwind.sim.plant_step(x, (k - 1) * h, h, zeros(4, 1), [], V);
            end
            energy = @(s) 0.5 * s(11:13)' * V.J * s(11:13);
            momentum = @(s) quadwind.vehicle.quat_to_rot(s(7:10)) * V.J * s(11:13);
            tc.verifyEqual(energy(x), energy(x0), 'RelTol', 1e-8);
            tc.verifyEqual(momentum(x), momentum(x0), 'AbsTol', 1e-8 * norm(momentum(x0)));
            f = @(~, s) quadwind.vehicle.deriv(s, zeros(4, 1), zeros(3, 1), V);
            [~, xs] = ode45(f, [0, 2], x0, odeset('RelTol', 1e-11, 'AbsTol', 1e-12));
            ref = xs(end, :)';
            ref(7:10) = ref(7:10) / norm(ref(7:10));
            tc.verifyLessThan(norm(x - ref), 1e-6);
        end

        function motorFollowsFirstOrderLag(tc)
            % Speeding up follows tau_up and slowing down tau_down: after one time
            % constant the rotor has covered 1 - 1/e of the step.
            V = tc.V;
            cases = [500, 600, V.tauUp; 600, 500, V.tauDown];
            for i = 1:2
                om0 = cases(i, 1);
                cmd = cases(i, 2);
                x = [zeros(6, 1); 1; 0; 0; 0; zeros(3, 1); om0 * ones(4, 1)];
                h = cases(i, 3) / 100;
                for k = 1:100
                    x = quadwind.sim.plant_step(x, (k - 1) * h, h, cmd * ones(4, 1), [], V);
                end
                tc.verifyEqual(x(14:17), (om0 + (cmd - om0) * (1 - exp(-1))) * ones(4, 1), ...
                    'AbsTol', 1e-6);
            end
        end

        function handLinearisationMatchesNumericalJacobian(tc)
            V = tc.V;
            L = quadwind.vehicle.hover_model(V);
            x0 = [0; 0; 10; zeros(9, 1)];
            u0 = zeros(4, 1);
            [Anum, Bnum] = numerical_jacobian(@(x, u) euler_deriv(x, u, V), x0, u0);
            tc.verifyLessThan(max(abs(Anum - L.A(1:12, 1:12)), [], 'all'), 1e-6);
            tc.verifyLessThan(max(abs(Bnum - L.B(1:12, :)), [], 'all'), 1e-6);
        end

    end
end

function d = euler_deriv(x, u, V)
    %EULER_DERIV  Nonlinear model in the coordinates of the linear model: [p; v; eta; w].
    eta = x(7:9);
    w = x(10:12);
    f = V.fHover + V.Ainv * u;
    om = sqrt(f / V.kf);
    s = [x(1:6); quadwind.vehicle.euler_to_quat(eta); w; om];
    ds = quadwind.vehicle.deriv(s, om, zeros(3, 1), V);
    r = eta(1);
    p = eta(2);
    W = [1, sin(r) * tan(p), cos(r) * tan(p); 0, cos(r), -sin(r); 0, sin(r) / cos(p), ...
        cos(r) / cos(p)];
    d = [ds(1:6); W * w; ds(11:13)];
end

function [A, B] = numerical_jacobian(f, x0, u0)
    h = 1e-6;
    n = numel(x0);
    m = numel(u0);
    A = zeros(n);
    B = zeros(n, m);
    for i = 1:n
        dx = zeros(n, 1);
        dx(i) = h;
        A(:, i) = (f(x0 + dx, u0) - f(x0 - dx, u0)) / (2 * h);
    end
    for i = 1:m
        du = zeros(m, 1);
        du(i) = h;
        B(:, i) = (f(x0, u0 + du) - f(x0, u0 - du)) / (2 * h);
    end
end
