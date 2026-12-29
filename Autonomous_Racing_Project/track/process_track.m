function track = process_track(raw_track, cfg)
%PROCESS_TRACK Convert raw waypoints into a uniform periodic spline track.
%   track = process_track(raw_track, cfg)
%
%   Steps:
%     1. Clean consecutive duplicates and ensure unique periodic node list.
%     2. Fit periodic cubic splines in chord-length parameter t.
%     3. Compute exact arc length L_total and resample uniformly to N points.
%     4. Refit periodic cubic splines in arc length s for x, y, w_left, w_right.
%     5. Compute tangent, left normal, unwrapped heading, signed curvature,
%        left/right boundaries, and geometric validity checks.

if nargin < 2 || isempty(cfg)
    cfg = default_config('FSD');
end

x_in  = raw_track.x(:);
y_in  = raw_track.y(:);
wl_in = raw_track.w_left(:);
wr_in = raw_track.w_right(:);

% Remove duplicate closing point if start and end coincide
if hypot(x_in(end) - x_in(1), y_in(end) - y_in(1)) < 1e-3 && numel(x_in) > 3
    x_in(end)  = [];
    y_in(end)  = [];
    wl_in(end) = [];
    wr_in(end) = [];
end

% Remove near-identical consecutive waypoints
keep = true(size(x_in));
for i = 2:numel(x_in)
    if hypot(x_in(i) - x_in(i - 1), y_in(i) - y_in(i - 1)) < 1e-3
        keep(i) = false;
    end
end
x_in  = x_in(keep);
y_in  = y_in(keep);
wl_in = wl_in(keep);
wr_in = wr_in(keep);

n_raw = numel(x_in);
if n_raw < 4
    error('process_track:InsufficientWaypoints', 'Track requires at least 4 unique waypoints.');
end

% Step 1: Chord-length parameterization over closed period [0, T_period)
seg_chord = hypot(diff([x_in; x_in(1)]), diff([y_in; y_in(1)]));
t_raw     = [0; cumsum(seg_chord(1:end-1))];
T_period  = sum(seg_chord);

% Step 2: Oversample periodic spline to integrate true arc length
N = cfg.track.n_points;
n_dense = N * cfg.track.spline_dense_mult;
t_dense = linspace(0, T_period, n_dense + 1)';
t_dense(end) = [];

[xd, ~, ~] = periodic_cubic_spline(t_raw, x_in, T_period, t_dense);
[yd, ~, ~] = periodic_cubic_spline(t_raw, y_in, T_period, t_dense);

ds_dense = hypot(diff([xd; xd(1)]), diff([yd; yd(1)]));
s_dense  = [0; cumsum(ds_dense(1:end-1))];
L_total  = sum(ds_dense);

% Map uniform arc-length samples back to chord parameter t
s_uniform = linspace(0, L_total, N + 1)';
s_uniform(end) = [];
ds = L_total / N;

s_dense_ext = [s_dense; L_total];
t_dense_ext = [t_dense; T_period];
t_query = interp1(s_dense_ext, t_dense_ext, s_uniform, 'linear');

x_u  = periodic_cubic_spline(t_raw, x_in,  T_period, t_query);
y_u  = periodic_cubic_spline(t_raw, y_in,  T_period, t_query);
wl_u = periodic_cubic_spline(t_raw, wl_in, T_period, t_query);
wr_u = periodic_cubic_spline(t_raw, wr_in, T_period, t_query);

% Step 3: Re-compute true arc-length spacing & refit periodic splines in s
ds_u = hypot(diff([x_u; x_u(1)]), diff([y_u; y_u(1)]));
s_u  = [0; cumsum(ds_u(1:end-1))];
L_u  = sum(ds_u);

s_final = linspace(0, L_u, N + 1)';
s_final(end) = [];
ds_final = L_u / N;

[x,  dx,  ddx] = periodic_cubic_spline(s_u, x_u,  L_u, s_final);
[y,  dy,  ddy] = periodic_cubic_spline(s_u, y_u,  L_u, s_final);
[w_left,  ~, ~] = periodic_cubic_spline(s_u, wl_u, L_u, s_final);
[w_right, ~, ~] = periodic_cubic_spline(s_u, wr_u, L_u, s_final);

% Ensure widths remain strictly positive after spline evaluation
w_left  = max(w_left,  0.1);
w_right = max(w_right, 0.1);

% Step 4: Frenet frame geometry (unit tangent, left unit normal, heading, curvature)
speed_param = hypot(dx, dy);
tx = dx ./ speed_param;
ty = dy ./ speed_param;
nx = -ty;  % Left-pointing unit normal
ny =  tx;

psi_wrapped = atan2(ty, tx);
psi         = unwrap(psi_wrapped);
kappa       = (dx .* ddy - dy .* ddx) ./ (speed_param .^ 3);

% Step 5: Left and right track boundaries
x_left  = x + w_left  .* nx;
y_left  = y + w_left  .* ny;
x_right = x - w_right .* nx;
y_right = y - w_right .* ny;

% Step 6: Geometric & periodic continuity validation
min_half_w    = min([w_left; w_right]);
min_req_w     = cfg.veh.effective_half_width;
width_valid   = min_half_w > (min_req_w + cfg.track.min_clearance_tol);

% Boundary curvature pinch check: (1 - kappa * w_left > 0) & (1 + kappa * w_right > 0)
pinch_left    = min(1.0 - kappa .* w_left);
pinch_right   = min(1.0 + kappa .* w_right);
no_pinch      = (pinch_left > 0.05) && (pinch_right > 0.05);

% Periodic closure seam diagnostics across N -> 1
seam_pos_gap  = abs(hypot(x(1) - x(end), y(1) - y(end)) - ds_final);
seam_ang_gap  = abs(atan2(sin(psi(1) - psi(end)), cos(psi(1) - psi(end))));
seam_kap_jump = abs(kappa(1) - kappa(end));

track = struct();
track.name        = raw_track.name;
track.source_type = raw_track.source_type;
track.N           = N;
track.ds          = ds_final;
track.L_total     = L_u;
track.s           = s_final;
track.x           = x;
track.y           = y;
track.dx          = dx;
track.dy          = dy;
track.ddx         = ddx;
track.ddy         = ddy;
track.tx          = tx;
track.ty          = ty;
track.nx          = nx;
track.ny          = ny;
track.psi         = psi;
track.psi_wrapped = psi_wrapped;
track.kappa       = kappa;
track.w_left      = w_left;
track.w_right     = w_right;
track.x_left      = x_left;
track.y_left      = y_left;
track.x_right     = x_right;
track.y_right     = y_right;

track.validation = struct( ...
    'width_valid',    width_valid, ...
    'no_pinch',       no_pinch, ...
    'min_half_width', min_half_w, ...
    'required_half_w', min_req_w, ...
    'pinch_left_min', pinch_left, ...
    'pinch_right_min', pinch_right, ...
    'max_abs_kappa',  max(abs(kappa)), ...
    'min_radius_m',   1.0 / max(max(abs(kappa)), 1e-6), ...
    'seam_pos_gap',   seam_pos_gap, ...
    'seam_ang_gap',   seam_ang_gap, ...
    'seam_kap_jump',  seam_kap_jump ...
);

if ~width_valid
    warning('process_track:NarrowTrack', ...
        'Track "%s" min half-width (%.2f m) is too narrow for car+margin (%.2f m).', ...
        track.name, min_half_w, min_req_w);
end
if ~no_pinch
    warning('process_track:BoundaryPinch', ...
        'Track "%s" has tight radius causing inner boundary pinch (min factor L=%.3f, R=%.3f).', ...
        track.name, pinch_left, pinch_right);
end
end
