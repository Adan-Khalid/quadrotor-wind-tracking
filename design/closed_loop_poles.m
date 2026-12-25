function T = closed_loop_poles(outFile, C, payload)
%CLOSED_LOOP_POLES  Closed-loop poles of the PID and LQR designs on the hover model.
%   T = closed_loop_poles(outFile, C, payload) closes each control law around the 15-state
%   hover model (docs/01_theory.md 1.7, with the position-error integral) discretised at
%   the control rate, and returns one row per pole. The LQR gain is used as designed. The
%   cascaded PID law (quadwind.ctrl.pid_step) is not written as a gain matrix, so it is
%   linearised about hover by central differences. The MPC gives exactly the LQR's command
%   whenever no bound is active (TestControllers), so its poles are the LQR's. Motor lag
%   and the one-step hold delay are not in this model.
%   Columns: controller, real_per_s and imag_rad_per_s (the continuous equivalent
%   log(z) / T_s), natural_frequency_rad_per_s, damping, magnitude_z. outFile '' saves
%   nothing. Needs src/ on the path.
V = quadwind.vehicle.params(C.vehicle, payload);
L = quadwind.ctrl.design_lqr(V, C.control);
gains = {'pid', pid_gain(V, C.control); 'lqr', L.K};
rows = cell(0, 6);
for i = 1:size(gains, 1)
    z = eig(L.Ad - L.Bd * gains{i, 2});
    s = log(z) / L.Ts;
    [~, order] = sort(abs(s));
    for k = order(:)'
        wn = abs(s(k));
        rows(end + 1, :) = {gains{i, 1}, real(s(k)), imag(s(k)), wn, ...
            -real(s(k)) / max(wn, eps), abs(z(k))}; %#ok<AGROW>
    end
end
T = cell2table(rows, 'VariableNames', {'controller', 'real_per_s', 'imag_rad_per_s', ...
    'natural_frequency_rad_per_s', 'damping', 'magnitude_z'});
if ~isempty(outFile)
    folder = fileparts(outFile);
    if ~isfolder(folder)
        mkdir(folder);
    end
    writetable(T, outFile);
end
end

function K = pid_gain(V, cfg)
%PID_GAIN  Gain of the PID law about hover, u = u_hover - K e, by central differences.
D = quadwind.ctrl.design_pid(V, cfg);
R.p = [0; 0; 10];
R.v = zeros(3, 1);
R.w = zeros(3, 1);
R.tvec = [0; 0; V.m * V.g];
R.uff = [V.m * V.g; 0; 0; 0];
n = 15;
K = zeros(4, n);
h = 1e-6;
for j = 1:n
    e = zeros(n, 1);
    e(j) = h;
    up = pid_wrench(e, R, D, V);
    e(j) = -h;
    down = pid_wrench(e, R, D, V);
    K(:, j) = -(up - down) / (2 * h);
end
end

function u = pid_wrench(e, R, D, V)
%PID_WRENCH  [thrust; torques] the PID asks for at error e = [p; v; eta; w; z] from hover.
x = [R.p + e(1:3); e(4:6); quadwind.vehicle.euler_to_quat(e(7:9)); e(10:12); zeros(4, 1)];
cs = struct('z', e(13:15), 'U', []);
u = V.A * quadwind.ctrl.pid_step(cs, x, R, 1, D, V);
end
