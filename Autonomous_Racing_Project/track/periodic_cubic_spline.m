function [val, d1, d2, pp] = periodic_cubic_spline(t_nodes, y_nodes, period, t_query)
%PERIODIC_CUBIC_SPLINE C2 periodic cubic spline solver using Base MATLAB.
%   [val, d1, d2, pp] = periodic_cubic_spline(t_nodes, y_nodes, period, t_query)
%
%   Fits a C0, C1, and C2 continuous periodic cubic spline through
%   (t_nodes, y_nodes) with period L, where t_nodes are strictly increasing
%   in [t_nodes(1), t_nodes(1) + period) and y(t + period) = y(t).
%
%   Works purely in Base MATLAB (no Curve Fitting Toolbox required).

t_nodes = t_nodes(:);
y_nodes = y_nodes(:);
n = numel(t_nodes);

if n < 3
    error('periodic_cubic_spline:TooFewPoints', 'At least 3 unique periodic knots are required.');
end
if numel(y_nodes) ~= n
    error('periodic_cubic_spline:SizeMismatch', 't_nodes and y_nodes must have equal length.');
end

% Close period interval [t_1, ..., t_n, t_1 + period]
t_ext = [t_nodes; t_nodes(1) + period];
y_ext = [y_nodes; y_nodes(1)];
h = diff(t_ext);

if any(h <= 0)
    error('periodic_cubic_spline:NonIncreasingKnots', 't_nodes must be strictly increasing within one period.');
end

% Assemble cyclic tridiagonal system A * M = rhs for second derivatives M_1..M_n
% Row i: h_{i-1}*M_{i-1} + 2*(h_{i-1} + h_i)*M_i + h_i*M_{i+1} = rhs_i
i_idx = (1:n)';
im1 = mod(i_idx - 2, n) + 1;
ip1 = mod(i_idx, n) + 1;

h_prev = h(im1);
h_curr = h(i_idx);

dy_curr = (y_ext(i_idx + 1) - y_ext(i_idx)) ./ h_curr;
dy_prev = (y_ext(im1 + 1)   - y_ext(im1))   ./ h_prev;
rhs = 6.0 * (dy_curr - dy_prev);

row_i = [i_idx; i_idx; i_idx];
col_j = [im1;   i_idx; ip1];
vals  = [h_prev; 2.0 * (h_prev + h_curr); h_curr];

A = sparse(row_i, col_j, vals, n, n);
M = A \ rhs;
M_ext = [M; M(1)];

% Store piecewise polynomial data
pp = struct();
pp.t_ext  = t_ext;
pp.y_ext  = y_ext;
pp.h      = h;
pp.M_ext  = M_ext;
pp.period = period;
pp.t0     = t_nodes(1);

if nargin < 4 || isempty(t_query)
    t_query = t_nodes;
end

orig_size = size(t_query);
tq = mod(t_query(:) - pp.t0, period) + pp.t0;

% Locate knot interval for each query point
idx = discretize(tq, t_ext);
% Guard floating-point edge case at exact upper endpoint
idx(isnan(idx)) = n;
idx = max(1, min(n, idx));

hi = h(idx);
u  = tq - t_ext(idx);
v  = t_ext(idx + 1) - tq;

Mi  = M_ext(idx);
Mip = M_ext(idx + 1);
yi  = y_ext(idx);
yip = y_ext(idx + 1);

val = (Mi .* (v.^3) + Mip .* (u.^3)) ./ (6.0 * hi) ...
    + (yi  ./ hi - Mi  .* hi / 6.0) .* v ...
    + (yip ./ hi - Mip .* hi / 6.0) .* u;

d1 = (-Mi .* (v.^2) + Mip .* (u.^2)) ./ (2.0 * hi) ...
   + (yip - yi) ./ hi - (Mip - Mi) .* hi / 6.0;

d2 = (Mi .* v + Mip .* u) ./ hi;

val = reshape(val, orig_size);
d1  = reshape(d1,  orig_size);
d2  = reshape(d2,  orig_size);
end
