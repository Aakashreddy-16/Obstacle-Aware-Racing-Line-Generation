function geom = evaluate_path_geometry(x, y)
%EVALUATE_PATH_GEOMETRY Compute periodic spline arc length, heading, and curvature.
%   geom = evaluate_path_geometry(x, y) evaluates exact C2 periodic cubic
%   spline geometry for closed-loop path coordinates (x, y) [N x 1].

x = x(:);
y = y(:);
N = numel(x);

ds = hypot(diff([x; x(1)]), diff([y; y(1)]));
ds = max(ds, 1e-6);
L_total = sum(ds);
s = [0; cumsum(ds(1:end-1))];

[~, dx, ddx] = periodic_cubic_spline(s, x, L_total, s);
[~, dy, ddy] = periodic_cubic_spline(s, y, L_total, s);

sp = max(hypot(dx, dy), 1e-9);
tx = dx ./ sp;
ty = dy ./ sp;
nx = -ty;
ny =  tx;

psi_wrapped = atan2(ty, tx);
psi         = unwrap(psi_wrapped);
kappa       = (dx .* ddy - dy .* ddx) ./ (sp .^ 3);

geom = struct();
geom.N           = N;
geom.x           = x;
geom.y           = y;
geom.s           = s;
geom.ds          = ds;
geom.L_total     = L_total;
geom.tx          = tx;
geom.ty          = ty;
geom.nx          = nx;
geom.ny          = ny;
geom.psi         = psi;
geom.psi_wrapped = psi_wrapped;
geom.kappa       = kappa;
end
