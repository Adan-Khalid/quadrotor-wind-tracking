function T = design_calculations(outFile)
%DESIGN_CALCULATIONS  The numbers that follow from the problem statement, before any simulation.
%   T = DESIGN_CALCULATIONS() reads config/vehicle.json, config/wind.json,
%   config/trajectory.json and config/control.json, prints the design table and
%   saves it to reports/design/design_table.csv.
%   T = DESIGN_CALCULATIONS(outFile) saves it to outFile instead; '' saves nothing.
%
%   Each row gives a block, a quantity, its value and unit, the formula it comes
%   from (equations in docs/01_theory.md) and what it means for the design.
%   Base MATLAB only. Every value here is a hand calculation from the configs;
%   none of it is a simulation result.

here = fileparts(mfilename('fullpath'));
root = fileparts(here);
if nargin < 1
    outFile = fullfile(root, 'reports', 'design', 'design_table.csv');
end
veh = read_json(fullfile(root, 'config', 'vehicle.json'));
wnd = read_json(fullfile(root, 'config', 'wind.json'));
trj = read_json(fullfile(root, 'config', 'trajectory.json'));
ctl = read_json(fullfile(root, 'config', 'control.json'));

rows = cell(0, 6);
g = veh.gravity_m_per_s2;

%% Vehicle: mass, inertia, arm, thrust limits
rotorPos = veh.rotor_positions_m;              % one row per rotor, metres, body frame
nRotor = size(rotorPos, 1);
mRotor = veh.rotor_mass_kg;
mFrame = veh.base_mass_kg + nRotor * mRotor;
zShift = nRotor * mRotor * mean(rotorPos(:, 3)) / mFrame;
J = diag(veh.base_inertia_kg_m2);
for k = 1:nRotor
    r = rotorPos(k, :)';
    J = J + mRotor * ((r' * r) * eye(3) - (r * r'));
end
arm = hypot(rotorPos(1, 1), rotorPos(1, 2));
kf = veh.motor_constant_N_s2_per_rad2;
km = veh.moment_constant_m;
wMax = veh.max_rotor_speed_rad_per_s;
fMax = kf * wMax^2;

rows = add(rows, 'vehicle', 'mass without payload m_0', mFrame, 'kg', ...
    'base + 4 rotor links', 'x500 model values');
rows = add(rows, 'vehicle', 'centre of mass shift from rotor links', zShift * 1e3, 'mm', ...
    'sum(m_r z_r) / m_0', 'small, so the body origin is used as the centre of mass');
rows = add(rows, 'vehicle', 'J_xx with rotor point masses', J(1, 1), 'kg m^2', ...
    'J_base + sum m_r (|r|^2 I - r r^T)', '');
rows = add(rows, 'vehicle', 'J_yy with rotor point masses', J(2, 2), 'kg m^2', 'same', '');
rows = add(rows, 'vehicle', 'J_zz with rotor point masses', J(3, 3), 'kg m^2', 'same', '');
rows = add(rows, 'vehicle', 'arm length', arm, 'm', 'hypot(x_r, y_r)', 'X layout');
rows = add(rows, 'vehicle', 'maximum thrust per rotor f_max', fMax, 'N', 'k_f w_max^2', ...
    'PX4 x500 motor model (docs/DATA_CARD.md)');
rows = add(rows, 'vehicle', 'yaw torque per newton of thrust', km, 'N m / N', ...
    'moment constant', sprintf(['a newton of thrust difference gives about %.0f times ', ...
    'less yaw torque than roll torque'], abs(rotorPos(1, 2)) / km));

%% Allocation: body force and torques from the four rotor thrusts
spin = ones(nRotor, 1);
spin(strcmp(veh.rotor_turning, 'cw')) = -1;    % ccw = +1, reaction torque is -spin km f
A = [ones(1, nRotor); rotorPos(:, 2)'; -rotorPos(:, 1)'; -(spin') * km];
rows = add(rows, 'allocation', 'rank of the allocation matrix', rank(A), '', ...
    '[1; y_k; -x_k; -s_k k_m]', 'must be 4: thrust, roll, pitch and yaw are all reachable');
rows = add(rows, 'allocation', 'condition number of the allocation matrix', cond(A), '', ...
    'cond(A)', 'large value: yaw needs big thrust differences');

%% Thrust margin for each payload, and the calm-air figure of eight
w = 2 * pi / trj.period_s;
t = linspace(0, trj.period_s, 20001);
ax = trj.half_length_x_m;
ay = trj.half_width_y_m;
pos = [ax * sin(w * t); ay * sin(2 * w * t)];
vel = [ax * w * cos(w * t); 2 * ay * w * cos(2 * w * t)];
acc = [-ax * w^2 * sin(w * t); -4 * ay * w^2 * sin(2 * w * t)];
jrk = [-ax * w^3 * cos(w * t); -8 * ay * w^3 * cos(2 * w * t)];
snp = [ax * w^4 * sin(w * t); 16 * ay * w^4 * sin(2 * w * t)];
speed = vecnorm(vel);
accH = vecnorm(acc);
lapLength = trapz(t, speed);

rows = add(rows, 'trajectory', 'lap length', lapLength, 'm', 'integral of |v| dt', '');
rows = add(rows, 'trajectory', 'length along x', 2 * max(abs(pos(1, :))), 'm', '2 A_x', '');
rows = add(rows, 'trajectory', 'width along y', 2 * max(abs(pos(2, :))), 'm', '2 A_y', '');
rows = add(rows, 'trajectory', 'peak speed', max(speed), 'm/s', '|v| on one lap', '');
rows = add(rows, 'trajectory', 'peak horizontal acceleration', max(accH), 'm/s^2', ...
    '|a| on one lap', '');
rows = add(rows, 'trajectory', 'peak jerk', max(vecnorm(jrk)), 'm/s^3', '', ...
    'sets the body rates the feedforward asks for');
rows = add(rows, 'trajectory', 'peak snap', max(vecnorm(snp)), 'm/s^4', '', ...
    'sets the body angular accelerations');
rows = add(rows, 'trajectory', 'peak tilt in calm air', atand(max(accH) / g), 'deg', ...
    'atan(|a_h| / g)', 'small enough for a hover linearisation');

payloads = veh.payload_options_kg(:)';
headline = NaN;
for p = payloads
    m = mFrame + p;
    fHover = m * g / nRotor;
    wHover = sqrt(fHover / kf);
    kd = nRotor * wHover * veh.rotor_drag_coefficient_N_s2_per_m_rad;
    force = [m * acc + kd * vel; m * g * ones(size(t))];
    peakFraction = max(vecnorm(force)) / (nRotor * fMax);
    label = sprintf('payload %.1f kg', p);
    rows = add(rows, label, 'thrust to weight', nRotor * fMax / (m * g), '', ...
        '4 f_max / (m g)', '');
    rows = add(rows, label, 'hover thrust share of maximum', fHover / fMax, '', ...
        'm g / (4 f_max)', '');
    rows = add(rows, label, 'hover rotor speed', wHover, 'rad/s', 'sqrt(f_h / k_f)', '');
    rows = add(rows, label, 'rotor drag coefficient at hover k_d', kd, 'N s/m', ...
        '4 w_h c_d', 'drag force per m/s of air-relative speed');
    rows = add(rows, label, 'peak collective thrust share, calm air', peakFraction, '', ...
        'max |m a + k_d v + m g e_z| / (4 f_max)', 'below 0.9 keeps calm flight unsaturated');
    if peakFraction < 0.9
        headline = p;
    end
end
rows = add(rows, 'choice', 'headline payload (rule in DECISIONS D3)', headline, 'kg', ...
    'heaviest option with calm-air peak share < 0.9', 'fixed before any gust run');

%% Wind: gust force against spare thrust, Dryden parameters
m = mFrame + headline;
wHover = sqrt(m * g / nRotor / kf);
kd = nRotor * wHover * veh.rotor_drag_coefficient_N_s2_per_m_rad;
spareLateral = sqrt((nRotor * fMax)^2 - (m * g)^2);
rows = add(rows, 'wind', 'largest steady side force at full thrust', spareLateral, 'N', ...
    'sqrt((4 f_max)^2 - (m g)^2)', 'what is left after holding the weight');
gustDir = [cosd(wnd.gust.toward_deg_from_east); sind(wnd.gust.toward_deg_from_east)];
meanDir = [cosd(wnd.mean_wind_toward_deg_from_east); sind(wnd.mean_wind_toward_deg_from_east)];
for amp = wnd.gust.amplitudes_m_per_s(:)'
    windVec = wnd.mean_wind_m_per_s * meanDir + amp * gustDir;
    side = kd * norm(windVec);
    force = [m * acc + kd * (vel - windVec); m * g * ones(size(t))];
    label = sprintf('gust %g m/s', amp);
    rows = add(rows, label, 'steady drag force in mean wind plus gust', side, 'N', ...
        'k_d |w_mean + w_gust|', '');
    rows = add(rows, label, 'tilt to hold position against it', atand(side / (m * g)), ...
        'deg', 'atan(F / (m g))', '');
    rows = add(rows, label, 'peak collective share on the lap in this wind', ...
        max(vecnorm(force)) / (nRotor * fMax), '', ...
        'max |m a + k_d (v - w) + m g e_z| / (4 f_max)', ...
        'static estimate; attitude torques need more on single motors');
end
riseRate = kd * wnd.gust.headline_amplitude_m_per_s / wnd.gust.rise_s;
rows = add(rows, 'wind', 'headline gust: drag force rise rate', riseRate, 'N/s', ...
    'k_d V_m / t_rise', '');

hFt = wnd.altitude_m / 0.3048;
ktToMs = 0.514444;
lw = hFt * 0.3048;
lu = hFt / (0.177 + 0.000823 * hFt)^1.2 * 0.3048;
w20 = wnd.w20_kt.(wnd.turbulence_level) * ktToMs;
sigmaW = 0.1 * w20;
sigmaU = sigmaW / (0.177 + 0.000823 * hFt)^0.4;
vFrozen = max(wnd.mean_wind_m_per_s, wnd.frozen_turbulence_speed_floor_m_per_s);
rows = add(rows, 'Dryden', 'scale length L_u = L_v', lu, 'm', ...
    'h / (0.177 + 0.000823 h)^1.2, h in ft', 'MIL-F-8785C low altitude');
rows = add(rows, 'Dryden', 'scale length L_w', lw, 'm', 'L_w = h', '');
rows = add(rows, 'Dryden', 'intensity sigma_u = sigma_v', sigmaU, 'm/s', ...
    'sigma_w / (0.177 + 0.000823 h)^0.4', '');
rows = add(rows, 'Dryden', 'intensity sigma_w', sigmaW, 'm/s', '0.1 W_20', '');
rows = add(rows, 'Dryden', 'time constant L_u / V', lu / vFrozen, 's', ...
    'frozen turbulence carried at V', 'slow drift: the sharp event is the 1-cosine gust');
rows = add(rows, 'Dryden', 'time constant L_w / V', lw / vFrozen, 's', '', '');

%% Cascaded PID by pole placement on the hover model
pid = ctl.pid;
wa = pid.attitude_natural_frequency_rad_per_s;
za = pid.attitude_damping;
wp = pid.position_natural_frequency_rad_per_s;
zp = pid.position_damping;
wi = pid.position_integral_fraction * wp;
wy = pid.yaw_natural_frequency_rad_per_s;
zy = pid.yaw_damping;
ts = 1 / ctl.control_rate_hz;
tauDown = veh.time_constant_down_s;
rows = add(rows, 'PID', 'position kp', wp^2 + 2 * zp * wp * wi, '1/s^2', ...
    '(s^2 + 2 z w s + w^2)(s + w_i)', 'acceleration per metre');
rows = add(rows, 'PID', 'position kd', 2 * zp * wp + wi, '1/s', 'same', '');
rows = add(rows, 'PID', 'position ki', wp^2 * wi, '1/s^3', 'same', '');
rows = add(rows, 'PID', 'attitude P (outer)', wa / (2 * za), '1/s', 'w_a / (2 z_a)', ...
    'rate command per radian');
rows = add(rows, 'PID', 'roll rate P (inner)', 2 * za * wa * J(1, 1), 'N m s', ...
    '2 z_a w_a J_xx', 'torque per rad/s');
rows = add(rows, 'PID', 'pitch rate P (inner)', 2 * za * wa * J(2, 2), 'N m s', ...
    '2 z_a w_a J_yy', '');
rows = add(rows, 'PID', 'yaw kp', wy^2 * J(3, 3), 'N m', 'w_y^2 J_zz', '');
rows = add(rows, 'PID', 'yaw kd', 2 * zy * wy * J(3, 3), 'N m s', '2 z_y w_y J_zz', '');
rows = add(rows, 'PID', 'loop separation w_a / w_p', wa / wp, '', '', ...
    'the poles of the whole design (closed_loop_poles.csv) show how far the loops interact');
rows = add(rows, 'PID', 'motor phase lag at w_a', atand(wa * tauDown), 'deg', ...
    'atan(w_a tau_down)', 'unmodelled in the design, eats phase margin');
rows = add(rows, 'PID', 'hold delay phase lag at w_a', rad2deg(wa * ts / 2), 'deg', ...
    'w_a T_s / 2', '');

%% LQR: Bryson weights and the textbook double-integrator check
bx = ctl.lqr.bryson_max_state;
bu = ctl.lqr.bryson_max_input;
[k1, k2, wn, zeta] = double_integrator_lqr(1 / bx.position_m^2, 1 / bx.velocity_m_per_s^2, ...
    1 / bu.collective_thrust_N^2, 1 / m);
rows = add(rows, 'LQR check', 'altitude gain on z (closed form)', k1, 'N/m', ...
    'sqrt(q_1 / r)', 'own Riccati solver must reproduce this');
rows = add(rows, 'LQR check', 'altitude gain on v_z (closed form)', k2, 'N s/m', ...
    'sqrt(q_2 / r + (2 / b) sqrt(q_1 / r))', '');
rows = add(rows, 'LQR check', 'altitude closed-loop natural frequency', wn, 'rad/s', ...
    'sqrt(b k_1)', '');
rows = add(rows, 'LQR check', 'altitude closed-loop damping', zeta, '', ...
    'b k_2 / (2 w_n)', '');
[k1, k2, wn, zeta] = double_integrator_lqr(1 / bx.angle_rad^2, 1 / bx.rate_rad_per_s^2, ...
    1 / bu.yaw_torque_N_m^2, 1 / J(3, 3));
rows = add(rows, 'LQR check', 'yaw gain on psi (closed form)', k1, 'N m', 'sqrt(q_1 / r)', '');
rows = add(rows, 'LQR check', 'yaw gain on r (closed form)', k2, 'N m s', ...
    'sqrt(q_2 / r + (2 / b) sqrt(q_1 / r))', '');
rows = add(rows, 'LQR check', 'yaw closed-loop natural frequency', wn, 'rad/s', ...
    'sqrt(b k_1)', '');
rows = add(rows, 'LQR check', 'yaw closed-loop damping', zeta, '', 'b k_2 / (2 w_n)', '');

%% MPC problem size and the cost of the unconstrained plan
nx = 15;
nu = nRotor;
nh = ctl.mpc.horizon_steps;
nz = nu * nh;
rows = add(rows, 'MPC', 'horizon', nh * ts, 's', 'N T_s', 'terminal LQR cost covers the rest');
rows = add(rows, 'MPC', 'decision variables', nz, '', 'n_u N', 'motor thrusts');
rows = add(rows, 'MPC', 'bounds', 2 * nz, '', '2 n_u N', 'always feasible: bounds only');
rows = add(rows, 'MPC', 'condensed Hessian, single precision', nz^2 * 4 / 1024, 'KiB', ...
    '4 (n_u N)^2 bytes', 'constant, computed once');
rows = add(rows, 'MPC', 'multiply-adds for the unconstrained plan', nz * nx, '', ...
    'n_u N n_x', 'the plan K_unc e, used whenever it breaks no bound');

%% Simulation step and run budget
hSim = ts / ctl.integrator_substeps;
rows = add(rows, 'simulation', 'plant step', hSim * 1e3, 'ms', 'T_s / substeps', '');
rows = add(rows, 'simulation', 'fastest plant mode times step', hSim / veh.time_constant_up_s, ...
    '', 'h / tau_up', 'far below the RK4 stability limit of about 2.8');
flight = trj.ramp_s + trj.laps * trj.period_s;
rows = add(rows, 'simulation', 'control steps per flight', flight * ctl.control_rate_hz, '', ...
    '(ramp + laps x period) f_c', '');
flights = numel(wnd.gust.amplitudes_m_per_s) * wnd.seeds.test_count * 3;
rows = add(rows, 'simulation', 'flights in the gust sweep', flights, '', ...
    'amplitudes x seeds x 3 controllers', '');

T = cell2table(rows, 'VariableNames', ...
    {'block', 'quantity', 'value', 'unit', 'formula', 'meaning'});
disp(T(:, 1:4));
if ~isempty(outFile)
    folder = fileparts(outFile);
    if ~isfolder(folder)
        mkdir(folder);
    end
    writetable(T, outFile);
end
end

function [k1, k2, wn, zeta] = double_integrator_lqr(q1, q2, r, b)
%DOUBLE_INTEGRATOR_LQR  Closed-form LQR gain for x1' = x2, x2' = b u, Q = diag(q1, q2), R = r.
%   From the Riccati equation: p2 = sqrt(q1 r) / b, p3 = sqrt(r (2 p2 + q2)) / b,
%   K = (b / r) [p2, p3]. Closed loop: s^2 + b k2 s + b k1.
k1 = sqrt(q1 / r);
k2 = sqrt(q2 / r + 2 / b * sqrt(q1 / r));
wn = sqrt(b * k1);
zeta = b * k2 / (2 * wn);
end

function rows = add(rows, block, name, value, unit, formula, meaning)
%ADD  Append one row. Every value is one number, so the CSV value column stays numeric.
assert(isnumeric(value) && isscalar(value), 'design:value', 'one number per row: %s', name);
rows(end + 1, :) = {block, name, value, unit, formula, meaning};
end

function s = read_json(file)
%READ_JSON  Read a JSON config file into a struct.
s = jsondecode(fileread(file));
end
