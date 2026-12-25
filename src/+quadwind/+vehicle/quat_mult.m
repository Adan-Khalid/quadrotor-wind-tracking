function c = quat_mult(a, b)
%QUAT_MULT  Hamilton product of two quaternions stored scalar first, c = a (x) b.
c = [a(1) * b(1) - a(2:4)' * b(2:4); ...
    a(1) * b(2:4) + b(1) * a(2:4) + cross(a(2:4), b(2:4))];
end
