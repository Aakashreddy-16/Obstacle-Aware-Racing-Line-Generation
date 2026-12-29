function [dx, info] = dynamic_bicycle_rhs(x, u, veh, tire_model)
%DYNAMIC_BICYCLE_RHS 6-state planar dynamic bicycle ODE with tire & aero physics.
%   [dx, info] = dynamic_bicycle_rhs(x, u, veh, tire_model)
%   State x = [X; Y; psi; vx; vy; r] (all SI units, ISO Z-up frame).
%   Control u = [delta; ax_cmd] where delta is front steer [rad] and ax_cmd
%   is requested longitudinal tire acceleration [m/s^2].

if nargin < 4 || isempty(tire_model)
    tire_model = 'pacejka';
end

% Unpack states
psi = x(3);
vx  = x(4);
vy  = x(5);
r   = x(6);

delta  = max(-veh.max_steer_rad, min(veh.max_steer_rad, u(1)));
ax_cmd = max(-veh.ax_brake_max,  min(veh.ax_accel_max,  u(2)));

% Speed magnitude & aerodynamic forces
v_sq = vx * vx + vy * vy;
v_mag = sqrt(v_sq);

if veh.use_aero
    F_drag = 0.5 * veh.rho_air * veh.CdA * v_sq;
    F_down = 0.5 * veh.rho_air * veh.ClA * v_sq;
else
    F_drag = 0.0;
    F_down = 0.0;
end

Fz_total = veh.mass * veh.g + F_down;
F_roll   = veh.Crr * Fz_total * (v_mag > 0.05);

% Powertrain traction limit + static/aero/transfer axle normal loads
if ax_cmd > 0 && v_mag > 1.0
    ax_power_cap = veh.P_max / (veh.mass * v_mag);
    ax_tire_req  = min(ax_cmd, ax_power_cap);
else
    ax_tire_req  = ax_cmd;
end

ax_net_est = ax_tire_req - (F_drag + F_roll) / veh.mass;

% Quasi-steady axle normal loads (50/50 aero split)
Fzf = (veh.lr / veh.L) * (veh.mass * veh.g) + 0.5 * F_down - (veh.cg_height / veh.L) * veh.mass * ax_net_est;
Fzr = (veh.lf / veh.L) * (veh.mass * veh.g) + 0.5 * F_down + (veh.cg_height / veh.L) * veh.mass * ax_net_est;
Fzf = max(Fzf, 0.05 * veh.mass * veh.g);
Fzr = max(Fzr, 0.05 * veh.mass * veh.g);

% Lateral tire forces & slip angles
[Fyf, Fyr, alpha_f, alpha_r] = tire_lateral_force(vx, vy, r, delta, Fzf, Fzr, veh, tire_model);

% Friction-circle cap on longitudinal tire force
Fx_tire_max = veh.mu * Fz_total;
Fy_total_est = abs(Fyf * cos(delta) + Fyr);
Fx_avail = sqrt(max(0.0, Fx_tire_max^2 - min(Fy_total_est, 0.99 * Fx_tire_max)^2));
Fx_tire = max(-Fx_avail, min(Fx_avail, veh.mass * ax_tire_req));

% Body-frame equations of motion
dvx = (Fx_tire - F_drag - F_roll - Fyf * sin(delta)) / veh.mass + vy * r;
dvy = (Fyf * cos(delta) + Fyr) / veh.mass - vx * r;
dr  = (veh.lf * Fyf * cos(delta) - veh.lr * Fyr) / veh.Iz;

% World-frame kinematics
dX   = vx * cos(psi) - vy * sin(psi);
dY   = vx * sin(psi) + vy * cos(psi);
dpsi = r;

% Prevent non-physical reverse velocity when stopping from forward motion
if vx <= 0.0 && dvx < 0.0
    dvx = 0.0;
end

dx = [dX; dY; dpsi; dvx; dvy; dr];

if nargout > 1
    info = struct();
    info.vx      = vx;
    info.vy      = vy;
    info.r       = r;
    info.beta    = atan2(vy, max(abs(vx), 0.1));
    info.delta   = delta;
    info.ax      = dvx - vy * r;
    info.ay      = dvy + vx * r;
    info.alpha_f = alpha_f;
    info.alpha_r = alpha_r;
    info.Fyf     = Fyf;
    info.Fyr     = Fyr;
    info.Fzf     = Fzf;
    info.Fzr     = Fzr;
end
end
