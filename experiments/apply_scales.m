function cfg = apply_scales(cfg, name, a, b)
%APPLY_SCALES  The control config with two tuning knobs moved by factors 2^a and 2^b.
%   cfg = apply_scales(cfg, name, a, b) for controller 'pid', 'lqr' or 'mpc' (E7):
%     pid       a: position-loop natural frequency, b: attitude-loop natural frequency
%     lqr, mpc  a: Bryson maxima for position and position integral,
%               b: Bryson maxima for angle and body rate
%   a = b = 0 gives the rule-based design of DECISIONS D8 to D10.
fa = 2^a;
fb = 2^b;
switch name
    case 'pid'
        cfg.pid.position_natural_frequency_rad_per_s = ...
            fa * cfg.pid.position_natural_frequency_rad_per_s;
        cfg.pid.attitude_natural_frequency_rad_per_s = ...
            fb * cfg.pid.attitude_natural_frequency_rad_per_s;
    case {'lqr', 'mpc'}
        x = cfg.lqr.bryson_max_state;
        x.position_m = fa * x.position_m;
        x.position_integral_m_s = fa * x.position_integral_m_s;
        x.angle_rad = fb * x.angle_rad;
        x.rate_rad_per_s = fb * x.rate_rad_per_s;
        cfg.lqr.bryson_max_state = x;
    otherwise
        error('apply_scales:name', 'unknown controller %s', name);
end
end
