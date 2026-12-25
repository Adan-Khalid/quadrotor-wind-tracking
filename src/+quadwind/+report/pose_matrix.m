function M = pose_matrix(p, R, scale, floorZ)
%POSE_MATRIX  4 x 4 transform that places a body-frame model at position p with attitude R.
%   M = quadwind.report.pose_matrix(p, R) maps a body point r to p + R r (R body to world).
%   M = quadwind.report.pose_matrix(p, R, scale) draws the model scale times larger about
%   its centre. M = quadwind.report.pose_matrix(p, R, scale, floorZ) instead flattens the
%   placed model onto the horizontal plane z = floorZ, straight below it, for its shadow
%   (the height is squeezed to a thousandth so the matrix stays invertible).
arguments
    p (3, 1) double
    R (3, 3) double
    scale (1, 1) double = 1
    floorZ (1, 1) double = NaN
end
M = [scale * R, p; 0, 0, 0, 1];
if ~isnan(floorZ)
    M = [1, 0, 0, 0; 0, 1, 0, 0; 0, 0, 1e-3, floorZ; 0, 0, 0, 1] * ...
        [1, 0, 0, 0; 0, 1, 0, 0; 0, 0, 1, -p(3); 0, 0, 0, 1] * M;
end
end
