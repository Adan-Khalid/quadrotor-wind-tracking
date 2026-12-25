function [f, scale] = desaturate(fCmd, V)
%DESATURATE  Fit motor commands into [0, f_max] by priority: roll and pitch, thrust, yaw.
%   [f, scale] = quadwind.ctrl.desaturate(fCmd, V) takes the four motor commands a
%   controller asked for and returns commands inside the motor range. When fCmd already
%   fits it is returned unchanged. Otherwise:
%     1. Split the request u = A f into collective thrust T, roll and pitch torques and
%        yaw torque.
%     2. Roll and pitch first: if their motor spread alone exceeds f_max, scale both
%        torques down by the same factor (scale(1) < 1) so the spread is exactly f_max.
%     3. Thrust next: shift all four motors by the same amount (changes T only) until
%        they fit.
%     4. Yaw last: keep the largest share scale(2) in [0, 1] of the yaw torque that fits.
%   This is the ablation of docs/DECISIONS.md D7: a plain clip instead changes all
%   four torque and thrust components at once in a way no controller asked for.
f = fCmd;
scale = [1, 1];
if all(fCmd >= 0 & fCmd <= V.fMax)
    return
end
u = V.A * fCmd;
base = V.Ainv * [u(1); 0; 0; 0];
rp = V.Ainv * [0; u(2); u(3); 0];
yaw = V.Ainv * [0; 0; 0; u(4)];
spread = max(rp) - min(rp);
if spread > V.fMax
    scale(1) = V.fMax / spread;
    rp = scale(1) * rp;
end
f = base + rp;
if max(f) > V.fMax
    f = f - (max(f) - V.fMax);
end
if min(f) < 0
    f = f - min(f);
end
k = 1;
for i = 1:4
    if yaw(i) > 0
        k = min(k, (V.fMax - f(i)) / yaw(i));
    elseif yaw(i) < 0
        k = min(k, -f(i) / yaw(i));
    end
end
scale(2) = max(k, 0);
f = min(max(f + scale(2) * yaw, 0), V.fMax);
end
