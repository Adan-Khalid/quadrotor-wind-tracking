function out = resize_image(img, h, w)
%RESIZE_IMAGE  Resample an RGB image to exactly h x w pixels by linear interpolation.
%   out = quadwind.report.resize_image(img, h, w) with base MATLAB only (interp2), so the
%   social preview and the animation frames get a fixed size whatever the screen
%   resolution of the machine that drew them.
[h0, w0, nc] = size(img);
if h0 == h && w0 == w
    out = img;
    return
end
[X, Y] = meshgrid(linspace(1, w0, w), linspace(1, h0, h));
out = zeros(h, w, nc, 'like', img);
for k = 1:nc
    out(:, :, k) = cast(round(interp2(double(img(:, :, k)), X, Y, 'linear')), 'like', img);
end
end
