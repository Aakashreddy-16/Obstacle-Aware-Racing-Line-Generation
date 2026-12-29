function [dx, info] = kinematic_bicycle_rhs(x, u, veh)
%KINEMATIC_BICYCLE_RHS Continuous-time kinematic bicycle model state derivatives.
%   [dx, info] = kinematic_bicycle_rhs(x, u, veh) computes derivatives for
%   state x = [X; Y; psi; v] with control u = [delta; ax_cmd].
%   Uses CG slip angle beta = atan((lr / L) * tan(delta)).

X     = x(1); %#ok<NASGU>
Y     = x(2); %#ok<NASGU>
psi   = x(3);
v     = x(4);

delta  = max(-veh.max_steer_rad, min(veh.max_steer_rad, u(1)));
ax_cmd = max(-veh.ax_brake_max, min(veh.ax_accel_max, u(2)));

beta = atan((veh.lr / veh.L) * tan(delta));
v_clamped = max(0.0, min(veh.v_max, v));

dX   = v_clamped * cos(psi + beta);
dY   = v_clamped * sin(psi + beta);
dpsi = (v_clamped / veh.L) * cos(beta) * tan(delta);
dv   = ax_cmd;

% Prevent reverse drift when braking at zero speed
if v <= 0.0 && dv < 0.0
    dv = 0.0;
end

dx = [dX; dY; dpsi; dv];

if nargout > 1
    info = struct();
    info.vx      = v_clamped * cos(beta);
    info.vy      = v_clamped * sin(beta);
    info.r       = dpsi;
    info.beta    = beta;
    info.delta   = delta;
    info.ax      = dv * cos(beta);
    info.ay      = v_clamped * dpsi;
    info.alpha_f = 0.0;
    info.alpha_r = 0.0;
    info.Fyf     = 0.0;
    info.Fyr     = 0.0;
end
end
