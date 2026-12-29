function sim = simulate_trajectory_sync(traj, track, cfg, tire_model)
%SIMULATE_TRAJECTORY_SYNC Drive the Dynamic Bicycle Model along a reference trajectory.
%   sim = simulate_trajectory_sync(traj, track, cfg, tire_model)
%
%   Integrates the 6-state Dynamic Bicycle Model (X, Y, psi, vx, vy, r)
%   using RK4 over uniform timesteps dt = cfg.sim.dt around one full closed
%   lap of 'traj'. Uses continuous segment-projected front-axle Stanley
%   steering + curvature/understeer feedforward + yaw-rate damping, plus
%   feedforward/PI speed control with dynamic load-transfer safety factor.

if nargin < 4 || isempty(tire_model)
    tire_model = cfg.sim.tire_model;
end

veh     = cfg.veh;
dt      = cfg.sim.dt;
v_scale = cfg.sim.speed_safety_factor;

% Initial state at start/finish (aligned with trajectory pose & speed)
v0 = v_scale * traj.vx(1);
xk = [ ...
    traj.x(1); ...
    traj.y(1); ...
    traj.psi_wrapped(1); ...
    v0; ...
    0.0; ...
    v0 * traj.kappa(1) ...
];

K_us       = (veh.mass / veh.L) * (veh.lr / veh.Cf - veh.lf / veh.Cr);
delta_prev = atan(veh.L * traj.kappa(1)) + K_us * (v0^2) * traj.kappa(1);
delta_prev = max(-veh.max_steer_rad, min(veh.max_steer_rad, delta_prev));

max_steps = ceil(2.5 * traj.lap_time / dt) + 50;
int_v_err = 0.0;

% Preallocate logs
t_log     = zeros(max_steps, 1);
X_log     = zeros(max_steps, 1);
Y_log     = zeros(max_steps, 1);
psi_log   = zeros(max_steps, 1);
vx_log    = zeros(max_steps, 1);
vy_log    = zeros(max_steps, 1);
r_log     = zeros(max_steps, 1);
delta_log = zeros(max_steps, 1);
ax_log    = zeros(max_steps, 1);
ay_log    = zeros(max_steps, 1);
af_log    = zeros(max_steps, 1);
ar_log    = zeros(max_steps, 1);
s_log     = zeros(max_steps, 1);
cte_log   = zeros(max_steps, 1);
herr_log  = zeros(max_steps, 1);

idx_curr      = 1;
s_total_prog  = 0.0;
s_prev        = traj.s(1);
lap_completed = false;
k_used        = max_steps;

% Controller gains
k_stanley = cfg.sim.stanley_gain;
k_soft    = cfg.sim.stanley_soft;
k_yaw     = cfg.sim.yaw_damp;
Kp_v      = 3.5;
Ki_v      = 0.8;

for k = 1:max_steps
    t_now = (k - 1) * dt;
    X   = xk(1);
    Y   = xk(2);
    psi = xk(3);
    vx  = xk(4);
    vy  = xk(5);
    r   = xk(6);

    % Continuous projection of CG onto closed reference trajectory
    [cte_cg, psi_cg, k_cg, v_ref_cg, ax_ref_cg, idx_curr] = project_onto_traj(X, Y, traj, idx_curr);

    % Track cumulative lap progress robustly across start/finish seam
    s_now   = traj.s(idx_curr);
    ds_step = s_now - s_prev;
    if ds_step < -0.5 * traj.length
        ds_step = ds_step + traj.length;
    elseif ds_step > 0.5 * traj.length
        ds_step = ds_step - traj.length;
    end
    s_total_prog = s_total_prog + max(0.0, ds_step);
    s_prev = s_now;

    h_err_cg = atan2(sin(psi - psi_cg), cos(psi - psi_cg));

    % Front-axle projection provides Stanley phase-lead damping while CG heading
    % avoids double-counting front-axle curvature advance lf * kappa.
    Xf = X + veh.lf * cos(psi);
    Yf = Y + veh.lf * sin(psi);
    [cte_f, ~, k_f, ~, ~, ~] = project_onto_traj(Xf, Yf, traj, idx_curr);

    v_speed   = hypot(vx, vy);
    k_ff      = 0.5 * (k_cg + k_f);
    delta_ff  = atan(veh.L * k_ff) + K_us * (v_speed^2) * k_ff;
    yaw_damp  = k_yaw * (r - v_speed * k_ff);
    delta_raw = delta_ff - h_err_cg - atan2(k_stanley * cte_f, v_speed + k_soft) - yaw_damp;

    % Apply steering slew rate and physical lock limits
    max_d_step = veh.max_steer_rate * dt;
    delta_cmd  = delta_prev + max(-max_d_step, min(max_d_step, delta_raw - delta_prev));
    delta_cmd  = max(-veh.max_steer_rad, min(veh.max_steer_rad, delta_cmd));
    delta_prev = delta_cmd;

    % Longitudinal feedforward + PI speed tracking
    v_tgt     = v_scale * v_ref_cg;
    v_err     = v_tgt - vx;
    int_v_err = max(-3.0, min(3.0, int_v_err + v_err * dt));
    ax_cmd    = (v_scale^2) * ax_ref_cg + Kp_v * v_err + Ki_v * int_v_err;
    ax_cmd    = max(-veh.ax_brake_max, min(veh.ax_accel_max, ax_cmd));

    u_curr = [delta_cmd; ax_cmd];
    [~, info] = dynamic_bicycle_rhs(xk, u_curr, veh, tire_model);

    % Log synchronized state
    t_log(k)     = t_now;
    X_log(k)     = X;
    Y_log(k)     = Y;
    psi_log(k)   = psi;
    vx_log(k)    = vx;
    vy_log(k)    = vy;
    r_log(k)     = info.r;
    delta_log(k) = info.delta;
    ax_log(k)    = info.ax;
    ay_log(k)    = info.ay;
    af_log(k)    = info.alpha_f;
    ar_log(k)    = info.alpha_r;
    s_log(k)     = s_total_prog;
    cte_log(k)   = cte_cg;
    herr_log(k)  = h_err_cg;

    if k > 20 && s_total_prog >= traj.length
        lap_completed = true;
        k_used = k;
        break;
    end

    if k < max_steps
        xk = rk4_step(@(s) dynamic_bicycle_rhs(s, u_curr, veh, tire_model), xk, dt);
    end
end

% Compute clearance to track boundaries along simulated path
if exist('track', 'var') && ~isempty(track)
    bnd_clear = zeros(k_used, 1);
    for k = 1:k_used
        d2 = (track.x - X_log(k)).^2 + (track.y - Y_log(k)).^2;
        [~, j] = min(d2);
        n_car = (X_log(k) - track.x(j)) * track.nx(j) + (Y_log(k) - track.y(j)) * track.ny(j);
        bnd_clear(k) = min(track.w_left(j) - n_car, track.w_right(j) + n_car) - 0.5 * veh.width;
    end
else
    bnd_clear = nan(k_used, 1);
end

sim = struct();
sim.traj_name        = traj.name;
sim.tire_model       = tire_model;
sim.lap_completed    = lap_completed;
sim.lap_time_actual  = t_log(k_used);
sim.lap_time_planned = traj.lap_time;
sim.t                = t_log(1:k_used);
sim.X                = X_log(1:k_used);
sim.Y                = Y_log(1:k_used);
sim.psi              = psi_log(1:k_used);
sim.vx               = vx_log(1:k_used);
sim.vy               = vy_log(1:k_used);
sim.speed            = hypot(sim.vx, sim.vy);
sim.r                = r_log(1:k_used);
sim.delta            = delta_log(1:k_used);
sim.ax               = ax_log(1:k_used);
sim.ay               = ay_log(1:k_used);
sim.alpha_f          = af_log(1:k_used);
sim.alpha_r          = ar_log(1:k_used);
sim.s_prog           = s_log(1:k_used);
sim.cte              = cte_log(1:k_used);
sim.heading_err      = herr_log(1:k_used);
sim.rms_cte_m        = sqrt(mean(sim.cte.^2));
sim.max_cte_m        = max(abs(sim.cte));
sim.rms_herr_deg     = rad2deg(sqrt(mean(sim.heading_err.^2)));
sim.min_wall_margin  = min(bnd_clear);
end

function [cte, psi_p, kappa_p, v_p, ax_p, idx_near] = project_onto_traj(X, Y, traj, idx_hint)
% Project point (X, Y) onto the closest segment adjacent to nearest waypoint.
N = traj.N;
cand = mod((idx_hint - 1) + (-8:25), N) + 1;
d2_cand = (traj.x(cand) - X).^2 + (traj.y(cand) - Y).^2;
[~, best_pos] = min(d2_cand);
i0 = cand(best_pos);

im1 = mod(i0 - 2, N) + 1;
ip1 = mod(i0, N) + 1;

best_d2 = inf;
xp = traj.x(i0);
yp = traj.y(i0);
psi_p = traj.psi_wrapped(i0);
kappa_p = traj.kappa(i0);
v_p = traj.vx(i0);
ax_p = traj.ax_tire(i0);
idx_near = i0;

pairs = [im1, i0; i0, ip1];
for p = 1:2
    ia = pairs(p, 1);
    ib = pairs(p, 2);
    vx_s = traj.x(ib) - traj.x(ia);
    vy_s = traj.y(ib) - traj.y(ia);
    l2   = max(vx_s * vx_s + vy_s * vy_s, 1e-9);
    u    = max(0.0, min(1.0, ((X - traj.x(ia)) * vx_s + (Y - traj.y(ia)) * vy_s) / l2));
    xc   = traj.x(ia) + u * vx_s;
    yc   = traj.y(ia) + u * vy_s;
    d2   = (X - xc)^2 + (Y - yc)^2;
    if d2 < best_d2
        best_d2  = d2;
        xp       = xc;
        yp       = yc;
        dpsi     = atan2(sin(traj.psi_wrapped(ib) - traj.psi_wrapped(ia)), ...
                         cos(traj.psi_wrapped(ib) - traj.psi_wrapped(ia)));
        psi_p    = traj.psi_wrapped(ia) + u * dpsi;
        kappa_p  = (1.0 - u) * traj.kappa(ia) + u * traj.kappa(ib);
        v_p      = (1.0 - u) * traj.vx(ia) + u * traj.vx(ib);
        ax_p     = (1.0 - u) * traj.ax_tire(ia) + u * traj.ax_tire(ib);
        if u < 0.5
            idx_near = ia;
        else
            idx_near = ib;
        end
    end
end

tx = cos(psi_p);
ty = sin(psi_p);
cte = (X - xp) * (-ty) + (Y - yp) * tx;
end
