function traj = solve_min_curvature_qp(track, cfg)
%SOLVE_MIN_CURVATURE_QP Iterative linearized QP minimum-curvature racing line.
%   traj = solve_min_curvature_qp(track, cfg)
%
%   Formulates lateral offset n along centerline unit normals as the
%   decision vector, enforces vehicle-width-buffered track boundaries as box
%   constraints, maintains exact periodic loop closure via circulant
%   derivative operators, and performs iterative relinearization around the
%   updated path (Heilmeier et al., 2019). Uses Optimization Toolbox
%   quadprog when available, with a Base MATLAB Projected Gradient QP fallback.

if nargin < 2 || isempty(cfg)
    cfg = default_config('FSD');
end

t_start = tic;
N = track.N;
veh = cfg.veh;
opt = cfg.opt;

% Fixed centerline reference coordinates & left unit normals
x0 = track.x(:);
y0 = track.y(:);
nx0 = track.nx(:);
ny0 = track.ny(:);

% Feasible lateral offset bounds [m] with car half-width + safety margin
eff_hw = veh.effective_half_width;
n_lb_total = -track.w_right(:) + eff_hw;
n_ub_total =  track.w_left(:)  - eff_hw;

if any(n_lb_total >= n_ub_total)
    error('solve_min_curvature_qp:InfeasibleBounds', ...
        'Track width is narrower than vehicle effective width (%.2f m).', 2 * eff_hw);
end

n_curr = zeros(N, 1);
use_quadprog = cfg.toolboxes.has_optim;
exitflag_last = 1;
outer_iters = 0;

for iter = 1:opt.qp_max_iter
    outer_iters = iter;
    xr = x0 + n_curr .* nx0;
    yr = y0 + n_curr .* ny0;

    % Compute current segment arc lengths & periodic derivative matrices
    ds_curr = hypot(diff([xr; xr(1)]), diff([yr; yr(1)]));
    ds_curr = max(ds_curr, 1e-4);
    [D1, D2, ds_avg] = build_periodic_diff_mats(ds_curr);

    xp  = D1 * xr;
    yp  = D1 * yr;
    xpp = D2 * xr;
    ypp = D2 * yr;

    v2 = xp.^2 + yp.^2;
    q  = max(v2 .^ 1.5, 1e-8);
    p  = xp .* ypp - yp .* xpp;
    k_ref = p ./ q;

    % Exact quotient-rule derivatives of discrete spline curvature wrt derivatives
    cxp  =  ypp ./ q - 3.0 * (p .* xp) ./ (q .* max(v2, 1e-8));
    cyp  = -xpp ./ q - 3.0 * (p .* yp) ./ (q .* max(v2, 1e-8));
    cxpp = -yp  ./ q;
    cypp =  xp  ./ q;

    Nx_diag = spdiags(nx0, 0, N, N);
    Ny_diag = spdiags(ny0, 0, N, N);

    J_x = (spdiags(cxp, 0, N, N) * D1 + spdiags(cxpp, 0, N, N) * D2) * Nx_diag;
    J_y = (spdiags(cyp, 0, N, N) * D1 + spdiags(cypp, 0, N, N) * D2) * Ny_diag;
    J_k = J_x + J_y;

    % Weighted squared curvature integral: min sum ds_avg * (k_ref + J_k*dn)^2
    W = spdiags(ds_avg, 0, N, N);
    H = 2.0 * (J_k' * W * J_k) + opt.qp_reg * speye(N);
    H = 0.5 * (H + H');
    f = 2.0 * (J_k' * (W * k_ref));

    dn_lb = n_lb_total - n_curr;
    dn_ub = n_ub_total - n_curr;

    if use_quadprog
        qp_opts = optimoptions('quadprog', 'Display', 'off', 'Algorithm', 'interior-point-convex', ...
            'MaxIterations', 400, 'OptimalityTolerance', 1e-8);
        [dn, ~, exitflag_last] = quadprog(H, f, [], [], [], [], dn_lb, dn_ub, zeros(N, 1), qp_opts);
        if isempty(dn) || exitflag_last <= 0
            dn = solve_box_qp_pgd(H, f, dn_lb, dn_ub, opt.qp_fallback_max_iter);
        end
    else
        dn = solve_box_qp_pgd(H, f, dn_lb, dn_ub, opt.qp_fallback_max_iter);
        exitflag_last = 1;
    end

    % Damped step while staying strictly inside bounds
    step_dn = opt.qp_step_damping * dn;
    n_next  = max(n_lb_total, min(n_ub_total, n_curr + step_dn));
    max_change = max(abs(n_next - n_curr));
    n_curr = n_next;

    if max_change < opt.qp_tol
        break;
    end
end

solve_time = toc(t_start);

x_opt = x0 + n_curr .* nx0;
y_opt = y0 + n_curr .* ny0;

traj = build_trajectory_struct('MinCurvatureQP', x_opt, y_opt, n_curr, track, cfg);
traj.method_info = struct( ...
    'solver',       ternary_str(use_quadprog, 'quadprog (Optimization Toolbox)', 'Base MATLAB Projected Gradient QP'), ...
    'used_fallback', ~use_quadprog, ...
    'solve_time_s', solve_time, ...
    'outer_iters',  outer_iters, ...
    'exitflag',     exitflag_last ...
);
end

function [D1, D2, ds_avg] = build_periodic_diff_mats(ds)
% Build non-uniform periodic 1st and 2nd derivative matrices over closed loop.
N = numel(ds);
idx = (1:N)';
im1 = mod(idx - 2, N) + 1;
ip1 = mod(idx, N) + 1;

hm = ds(im1);
hp = ds(idx);
ds_avg = 0.5 * (hm + hp);

% First derivative weights
a1 = -hp ./ (hm .* (hm + hp));
b1 = (hp - hm) ./ (hm .* hp);
c1 =  hm ./ (hp .* (hm + hp));

% Second derivative weights
a2 =  2.0 ./ (hm .* (hm + hp));
b2 = -2.0 ./ (hm .* hp);
c2 =  2.0 ./ (hp .* (hm + hp));

rows = [idx; idx; idx];
cols = [im1; idx; ip1];
D1 = sparse(rows, cols, [a1; b1; c1], N, N);
D2 = sparse(rows, cols, [a2; b2; c2], N, N);
end

function x = solve_box_qp_pgd(H, f, lb, ub, max_iter)
% Spectral Projected Gradient (Barzilai-Borwein) solver for strictly convex box QP.
n = numel(f);
x = max(lb, min(ub, zeros(n, 1)));
g = H * x + f;

% Initial conservative step from Gershgorin upper eigenvalue bound
L_est = full(max(sum(abs(H), 2)));
alpha = 1.0 / max(L_est, 1.0);

for k = 1:max_iter
    x_new = max(lb, min(ub, x - alpha * g));
    s = x_new - x;
    if norm(s, inf) < 1e-6
        x = x_new;
        break;
    end
    g_new = H * x_new + f;
    y = g_new - g;
    sy = s' * y;
    ss = s' * s;
    if sy > 1e-14
        if mod(k, 2) == 0
            alpha = ss / sy;
        else
            alpha = sy / max(y' * y, 1e-14);
        end
        alpha = max(1e-7, min(1e3, alpha));
    else
        alpha = 1.0 / max(L_est, 1.0);
    end
    x = x_new;
    g = g_new;
end
end

function out = ternary_str(cond, a, b)
if cond
    out = a;
else
    out = b;
end
end
