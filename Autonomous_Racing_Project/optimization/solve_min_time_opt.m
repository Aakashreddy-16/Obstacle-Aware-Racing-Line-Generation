function traj = solve_min_time_opt(track, cfg, warm_traj)
%SOLVE_MIN_TIME_OPT Direct minimum-time trajectory optimization using fmincon.
%   traj = solve_min_time_opt(track, cfg, warm_traj)
%
%   Formulates a genuine spatial minimum-time nonlinear program (NLP) over
%   M periodic collocation stations with K smooth periodic spline path
%   knots and nodal velocities: z = [c_knots; v_nodes].
%     Minimize:   Total lap time sum( 2*ds_i / (v_i + v_{i+1}) )
%     Subject to: Track boundary & vehicle-width limits (both knots & eval nodes)
%                 Periodic C2 loop closure (via periodic cubic spline basis)
%                 Cornering lateral friction limit (incl. aero downforce)
%                 Combined longitudinal-lateral friction ellipse (accel & brake)
%                 Powertrain power cap & aero drag
%                 Maximum front-wheel steering angle curvature limit
%
%   Uses Optimization Toolbox fmincon (SQP / interior-point) when available,
%   and falls back to a Base MATLAB periodic spline direct lap-time search.

if nargin < 2 || isempty(cfg)
    cfg = default_config('FSD');
end
if nargin < 3
    warm_traj = [];
end

t_start = tic;
N   = track.N;
veh = cfg.veh;
opt = cfg.opt;

eff_hw = veh.effective_half_width;
n_lb_full = -track.w_right(:) + eff_hw;
n_ub_full =  track.w_left(:)  - eff_hw;

% Select warm-start offset on full grid
if ~isempty(warm_traj) && isfield(warm_traj, 'n_offset')
    n0_full = warm_traj.n_offset(:);
else
    n0_full = zeros(N, 1);
end
n0_full = max(n_lb_full, min(n_ub_full, n0_full));

use_fmincon = cfg.toolboxes.has_optim;

if use_fmincon
    M = min(N, opt.mintime_n_nodes);
    K = min(M, opt.mintime_n_knots);

    idx_sub = round(linspace(1, N, M + 1));
    idx_sub(end) = [];
    idx_sub = idx_sub(:);

    idx_k = round(linspace(1, N, K + 1));
    idx_k(end) = [];
    idx_k = idx_k(:);

    s_eval  = track.s(idx_sub);
    s_knots = track.s(idx_k);

    % Build periodic cubic spline basis matrices Phi_eval (M x K) and Phi_full (N x K)
    Phi_eval = build_periodic_spline_basis(s_knots, track.L_total, s_eval);
    Phi_full = build_periodic_spline_basis(s_knots, track.L_total, track.s);

    xr0 = track.x(idx_sub);
    yr0 = track.y(idx_sub);
    nx0 = track.nx(idx_sub);
    ny0 = track.ny(idx_sub);

    n_lb_m = n_lb_full(idx_sub);
    n_ub_m = n_ub_full(idx_sub);

    c_init   = max(n_lb_full(idx_k), min(n_ub_full(idx_k), n0_full(idx_k)));
    n_init_m = max(n_lb_m, min(n_ub_m, Phi_eval * c_init));
    vel_init = compute_velocity_profile(xr0 + n_init_m .* nx0, yr0 + n_init_m .* ny0, veh, opt);
    v_init   = max(veh.v_min, min(veh.v_max, vel_init.vx));

    ds_ref = hypot(diff([xr0; xr0(1)]), diff([yr0; yr0(1)]));
    [D1_ref, D2_ref] = build_coarse_diff_mats(ds_ref);

    % Normalized decision vector z = [c_scaled; v_scaled] in O(1)
    n_scale = max([max(abs(n_lb_m)); max(abs(n_ub_m)); 1.0]);
    v_scale = veh.v_max;

    z0 = [c_init / n_scale; v_init / v_scale];
    lb = [n_lb_full(idx_k) / n_scale; (veh.v_min * ones(M, 1)) / v_scale];
    ub = [n_ub_full(idx_k) / n_scale; (veh.v_max * ones(M, 1)) / v_scale];

    prob = struct();
    prob.xr0      = xr0;
    prob.yr0      = yr0;
    prob.nx0      = nx0;
    prob.ny0      = ny0;
    prob.Phi_eval = Phi_eval;
    prob.D1       = D1_ref;
    prob.D2       = D2_ref;
    prob.K        = K;
    prob.M        = M;
    prob.n_lb_m   = n_lb_m;
    prob.n_ub_m   = n_ub_m;
    prob.n_scale  = n_scale;
    prob.v_scale  = v_scale;
    prob.veh      = veh;
    prob.opt      = opt;

    nlp_opts = optimoptions('fmincon', ...
        'Algorithm', 'sqp', ...
        'Display', 'off', ...
        'MaxIterations', opt.mintime_max_iter, ...
        'MaxFunctionEvaluations', opt.mintime_max_fevals, ...
        'ConstraintTolerance', 1e-4, ...
        'OptimalityTolerance', 1e-4, ...
        'StepTolerance', 1e-6);

    [z_opt, ~, exitflag, output] = fmincon( ...
        @(z) mintime_obj(z, prob), z0, [], [], [], [], lb, ub, ...
        @(z) mintime_con(z, prob), nlp_opts);

    if exitflag <= 0
        nlp_opts_ip = optimoptions('fmincon', ...
            'Algorithm', 'interior-point', ...
            'Display', 'off', ...
            'MaxIterations', opt.mintime_max_iter, ...
            'MaxFunctionEvaluations', opt.mintime_max_fevals, ...
            'ConstraintTolerance', 1e-4);
        [z_ip, f_ip, ef_ip, out_ip] = fmincon( ...
            @(z) mintime_obj(z, prob), z0, [], [], [], [], lb, ub, ...
            @(z) mintime_con(z, prob), nlp_opts_ip);
        if ef_ip > exitflag || (ef_ip > 0 && f_ip < mintime_obj(z_opt, prob))
            z_opt    = z_ip;
            exitflag = ef_ip;
            output   = out_ip;
        end
    end

    c_opt  = z_opt(1:K) * n_scale;
    n_full = max(n_lb_full, min(n_ub_full, Phi_full * c_opt));

    solver_desc = 'fmincon SQP (Periodic Spline Basis)';
    nlp_iters   = output.iterations;
else
    [n_full, nlp_iters] = solve_mintime_fallback(track, n0_full, n_lb_full, n_ub_full, veh, opt);
    exitflag = 1;
    solver_desc = 'Base MATLAB Direct Lap-Time Spline Search';
end

solve_time = toc(t_start);

x_opt = track.x(:) + n_full .* track.nx(:);
y_opt = track.y(:) + n_full .* track.ny(:);

traj = build_trajectory_struct('MinTimeNLP', x_opt, y_opt, n_full, track, cfg);
traj.method_info = struct( ...
    'solver',        solver_desc, ...
    'used_fallback', ~use_fmincon, ...
    'solve_time_s',  solve_time, ...
    'iterations',    nlp_iters, ...
    'exitflag',      exitflag ...
);
end

function Phi = build_periodic_spline_basis(s_knots, L_total, s_eval)
K = numel(s_knots);
M = numel(s_eval);
Phi = zeros(M, K);
for j = 1:K
    e = zeros(K, 1);
    e(j) = 1.0;
    Phi(:, j) = periodic_cubic_spline(s_knots, e, L_total, s_eval);
end
end

function J = mintime_obj(z, p)
K = p.K;
M = p.M;
c = z(1:K) * p.n_scale;
n = p.Phi_eval * c;
v = max(z(K+1:K+M) * p.v_scale, p.veh.v_min);

x = p.xr0 + n .* p.nx0;
y = p.yr0 + n .* p.ny0;

dx_seg = [x(2:end); x(1)] - x;
dy_seg = [y(2:end); y(1)] - y;
ds_seg = sqrt(dx_seg.^2 + dy_seg.^2 + 1e-8);

v_next = [v(2:end); v(1)];
J = sum((2.0 * ds_seg) ./ (v + v_next));

% Small closed-loop spline knot smoothness regularizer prevents collocation ringing
if p.opt.mintime_smooth_reg > 0
    d2c = c([2:K, 1]) - 2.0 * c + c([K, 1:K-1]);
    J = J + p.opt.mintime_smooth_reg * sum(d2c.^2);
end
end

function [c, ceq] = mintime_con(z, p)
K   = p.K;
M   = p.M;
veh = p.veh;
c_k = z(1:K) * p.n_scale;
n   = p.Phi_eval * c_k;
v   = max(z(K+1:K+M) * p.v_scale, veh.v_min);

x = p.xr0 + n .* p.nx0;
y = p.yr0 + n .* p.ny0;

dx_seg = [x(2:end); x(1)] - x;
dy_seg = [y(2:end); y(1)] - y;
ds_seg = sqrt(dx_seg.^2 + dy_seg.^2 + 1e-8);

xp  = p.D1 * x;
yp  = p.D1 * y;
xpp = p.D2 * x;
ypp = p.D2 * y;

v2_param = xp.^2 + yp.^2 + 1e-8;
kappa = (xp .* ypp - yp .* xpp) ./ (v2_param .^ 1.5);

% 1. Nodal lateral cornering constraint
if veh.use_aero
    g_eff_node = veh.g + (0.5 * veh.rho_air * veh.ClA .* (v.^2)) / veh.mass;
else
    g_eff_node = veh.g * ones(M, 1);
end
ay_node    = (v.^2) .* kappa;
u_lat_n_sq = (ay_node ./ (veh.mu * g_eff_node)).^2;
c_lat_node = u_lat_n_sq - 1.0;

% 2. Segment longitudinal-lateral friction ellipse (trapezoidal lateral average)
v_next = [v(2:end); v(1)];
v_mid  = 0.5 * (v + v_next);

if veh.use_aero
    g_eff_mid  = veh.g + (0.5 * veh.rho_air * veh.ClA .* (v_mid.^2)) / veh.mass;
    a_drag_mid = (0.5 * veh.rho_air * veh.CdA .* (v_mid.^2)) / veh.mass;
else
    g_eff_mid  = veh.g * ones(M, 1);
    a_drag_mid = zeros(M, 1);
end
a_loss_mid = a_drag_mid + veh.Crr * g_eff_mid;

ax_req  = (v_next.^2 - v.^2) ./ (2.0 * ds_seg);
ax_tire = ax_req + a_loss_mid;

eps_s  = p.opt.mintime_fc_eps;
ax_pos = 0.5 * (ax_tire + sqrt(ax_tire.^2 + eps_s^2));
ax_neg = 0.5 * (-ax_tire + sqrt(ax_tire.^2 + eps_s^2));

u_lat_seg_sq = 0.5 * (u_lat_n_sq + [u_lat_n_sq(2:end); u_lat_n_sq(1)]);
ax_acc_cap   = min(veh.ax_accel_max, veh.mu * g_eff_mid);
ax_brk_cap   = min(veh.ax_brake_max, veh.mu * g_eff_mid);

c_fc_acc = (ax_pos ./ ax_acc_cap).^2 + u_lat_seg_sq - 1.0;
c_fc_brk = (ax_neg ./ ax_brk_cap).^2 + u_lat_seg_sq - 1.0;

% 3. Powertrain peak power cap
c_pwr = (ax_pos .* veh.mass .* v_mid) / veh.P_max - 1.0;

% 4. Bicycle geometric steering limit
k_steer_max = tan(veh.max_steer_rad) / veh.L;
c_steer     = (kappa ./ k_steer_max).^2 - 1.0;

% 5. Collocation-node track boundary constraints
c_bnd_l = n - p.n_ub_m;
c_bnd_r = p.n_lb_m - n;

c   = [c_lat_node; c_fc_acc; c_fc_brk; c_pwr; c_steer; c_bnd_l; c_bnd_r];
ceq = [];
end

function [D1, D2] = build_coarse_diff_mats(ds)
M = numel(ds);
idx = (1:M)';
im1 = mod(idx - 2, M) + 1;
ip1 = mod(idx, M) + 1;

hm = max(ds(im1), 1e-4);
hp = max(ds(idx), 1e-4);

a1 = -hp ./ (hm .* (hm + hp));
b1 = (hp - hm) ./ (hm .* hp);
c1 =  hm ./ (hp .* (hm + hp));

a2 =  2.0 ./ (hm .* (hm + hp));
b2 = -2.0 ./ (hm .* hp);
c2 =  2.0 ./ (hp .* (hm + hp));

rows = [idx; idx; idx];
cols = [im1; idx; ip1];
D1 = sparse(rows, cols, [a1; b1; c1], M, M);
D2 = sparse(rows, cols, [a2; b2; c2], M, M);
end

function [n_best, total_iters] = solve_mintime_fallback(track, n0_full, n_lb_full, n_ub_full, veh, opt)
% Base MATLAB fallback: periodic knot coordinate search minimizing exact lap time.
N = track.N;
K = 28;
idx_knots = round(linspace(1, N, K + 1));
idx_knots(end) = [];
s_knots = track.s(idx_knots);
n_knots = n0_full(idx_knots);

n_best = n0_full;
best_time = eval_lap_time(n_best, track, veh, opt);
step_sizes = [0.6, 0.25, 0.1];
total_iters = 0;

for pass = 1:min(numel(step_sizes), opt.mintime_fallback_iters + 1)
    step = step_sizes(pass);
    for k = 1:K
        total_iters = total_iters + 1;
        for dir = [-1, 1]
            cand_knots = n_knots;
            cand_knots(k) = cand_knots(k) + dir * step;
            n_cand = periodic_cubic_spline(s_knots, cand_knots, track.L_total, track.s);
            n_cand = max(n_lb_full, min(n_ub_full, n_cand));
            t_cand = eval_lap_time(n_cand, track, veh, opt);
            if t_cand < best_time - 1e-4
                best_time = t_cand;
                n_knots(k) = n_cand(idx_knots(k));
                n_best = n_cand;
            end
        end
    end
end
end

function t_lap = eval_lap_time(n_vec, track, veh, opt)
x = track.x(:) + n_vec .* track.nx(:);
y = track.y(:) + n_vec .* track.ny(:);
vel = compute_velocity_profile(x, y, veh, opt);
t_lap = vel.lap_time;
end
