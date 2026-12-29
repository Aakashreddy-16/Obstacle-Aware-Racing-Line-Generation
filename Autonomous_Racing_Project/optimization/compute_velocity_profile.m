function vel = compute_velocity_profile(x, y, veh, opt)
%COMPUTE_VELOCITY_PROFILE Closed-loop minimum-time velocity profile.
%   vel = compute_velocity_profile(x, y, veh, opt)
%
%   Computes cornering speed ceiling from lateral friction + aero downforce,
%   followed by converged closed-loop forward acceleration and backward
%   braking passes obeying the coupled friction circle, powertrain power cap,
%   aerodynamic drag, and rolling resistance.

if nargin < 4 || isempty(opt)
    opt = struct('vel_conv_tol', 1e-4);
end

geom  = evaluate_path_geometry(x, y);
N     = geom.N;
ds    = geom.ds;
kappa = geom.kappa;
abs_k = abs(kappa);

% Step 1: Lateral cornering ceiling v_lat <= sqrt(mu*g / (|kappa| - k_down))
if veh.use_aero
    k_down = (veh.mu * veh.rho_air * veh.ClA) / (2.0 * veh.mass);
else
    k_down = 0.0;
end

v_ceil = zeros(N, 1);
for i = 1:N
    denom = abs_k(i) - k_down;
    if denom > 1e-7
        v_lat = sqrt((veh.mu * veh.g) / denom);
    else
        v_lat = veh.v_max;
    end
    v_ceil(i) = max(veh.v_min, min(veh.v_max, v_lat));
end

% Step 2: Closed-loop forward acceleration pass (wrap until converged)
v = v_ceil;
for pass = 1:5
    v_prev_start = v(1);
    for i = 1:N
        ip1 = mod(i, N) + 1;
        vi  = v(i);

        % Use max local curvature across segment endpoints to guard peak ay
        k_seg = max(abs_k(i), abs_k(ip1));

        if veh.use_aero
            g_eff  = veh.g + (0.5 * veh.rho_air * veh.ClA * vi^2) / veh.mass;
            a_drag = (0.5 * veh.rho_air * veh.CdA * vi^2) / veh.mass;
        else
            g_eff  = veh.g;
            a_drag = 0.0;
        end
        a_loss = a_drag + veh.Crr * g_eff;

        ay_curr = vi^2 * k_seg;
        ay_max  = veh.mu * g_eff;
        ry      = min(1.0, ay_curr / max(ay_max, 1e-6));

        ax_tire_cap = min(veh.ax_accel_max, ay_max) * sqrt(max(0.0, 1.0 - ry^2));
        ax_pwr_cap  = veh.P_max / (veh.mass * max(vi, 1.0));
        ax_net      = min(ax_tire_cap, ax_pwr_cap) - a_loss;

        v_sq_next = max(veh.v_min^2, vi^2 + 2.0 * ax_net * ds(i));
        v(ip1) = min(v(ip1), sqrt(v_sq_next));
    end
    if pass >= 2 && abs(v(1) - v_prev_start) < opt.vel_conv_tol
        break;
    end
end

% Step 3: Closed-loop backward braking pass (self-consistent FC at entry speed)
for pass = 1:8
    v_prev_end = v(end);
    for i = N:-1:1
        ip1 = mod(i, N) + 1;
        v_next = v(ip1);

        % Fixed-point refinement so friction ellipse holds at node i speed v(i)
        v_est = min(v(i), v_next);
        v_cand = v_est;
        for fp = 1:4
            v_chk = max(v_est, v_next);
            if veh.use_aero
                g_eff  = veh.g + (0.5 * veh.rho_air * veh.ClA * v_chk^2) / veh.mass;
                a_drag = (0.5 * veh.rho_air * veh.CdA * v_chk^2) / veh.mass;
            else
                g_eff  = veh.g;
                a_drag = 0.0;
            end
            a_loss = a_drag + veh.Crr * g_eff;

            ay_chk  = max(v_chk^2 * abs_k(i), v_next^2 * abs_k(ip1));
            ay_max  = veh.mu * g_eff;
            ry      = min(1.0, ay_chk / max(ay_max, 1e-6));

            ax_brk_tire = min(veh.ax_brake_max, ay_max) * sqrt(max(0.0, 1.0 - ry^2));
            ax_brk_tot  = ax_brk_tire + a_loss;

            v_cand = min(v(i), sqrt(v_next^2 + 2.0 * ax_brk_tot * ds(i)));
            v_est  = 0.5 * (v_est + v_cand);
        end
        v(i) = min(v(i), v_cand);
    end
    if pass >= 2 && abs(v(end) - v_prev_end) < opt.vel_conv_tol
        break;
    end
end

% Step 4: Elapsed time, accelerations, & friction-circle diagnostics
v_next_vec = [v(2:end); v(1)];
dt_seg     = 2.0 * ds ./ max(v + v_next_vec, 1e-3);
t          = [0; cumsum(dt_seg(1:end-1))];
lap_time   = sum(dt_seg);

ax = (v_next_vec.^2 - v.^2) ./ (2.0 * ds);
ay = (v.^2) .* kappa;

if veh.use_aero
    g_eff_vec  = veh.g + (0.5 * veh.rho_air * veh.ClA .* (v.^2)) / veh.mass;
    a_drag_vec = (0.5 * veh.rho_air * veh.CdA .* (v.^2)) / veh.mass;
else
    g_eff_vec  = veh.g * ones(N, 1);
    a_drag_vec = zeros(N, 1);
end
a_loss_vec = a_drag_vec + veh.Crr * g_eff_vec;
ax_tire    = ax + a_loss_vec;

ax_cap_vec = zeros(N, 1);
pos_mask   = ax_tire >= 0;
ax_cap_vec(pos_mask)  = min(veh.ax_accel_max, veh.mu * g_eff_vec(pos_mask));
ax_cap_vec(~pos_mask) = min(veh.ax_brake_max, veh.mu * g_eff_vec(~pos_mask));

ay_cap_vec = veh.mu * g_eff_vec;
fc_usage   = hypot(ax_tire ./ max(ax_cap_vec, 1e-6), ay ./ max(ay_cap_vec, 1e-6));

vel = struct();
vel.geom       = geom;
vel.s          = geom.s;
vel.ds         = ds;
vel.L_total    = geom.L_total;
vel.kappa      = kappa;
vel.psi        = geom.psi;
vel.v_ceil     = v_ceil;
vel.vx         = v;
vel.ax         = ax;
vel.ay         = ay;
vel.ax_tire    = ax_tire;
vel.g_eff      = g_eff_vec;
vel.fc_usage   = fc_usage;
vel.dt_seg     = dt_seg;
vel.t          = t;
vel.lap_time   = lap_time;
vel.v_mean     = mean(v);
vel.v_max_ach  = max(v);
vel.v_min_ach  = min(v);
end
