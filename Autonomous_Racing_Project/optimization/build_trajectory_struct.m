function traj = build_trajectory_struct(name, x, y, n_offset, track, cfg)
%BUILD_TRAJECTORY_STRUCT Package optimized coordinates and velocity profile.
%   traj = build_trajectory_struct(name, x, y, n_offset, track, cfg)
%   computes high-resolution periodic path geometry, closed-loop velocity
%   profile, feedforward steering command, and boundary clearances.

vel  = compute_velocity_profile(x, y, cfg.veh, cfg.opt);
geom = vel.geom;

% Feedforward front wheel steering angle (kinematic + linear understeer term)
veh = cfg.veh;
K_us = (veh.mass / veh.L) * (veh.lr / veh.Cf - veh.lf / veh.Cr);
delta_ff = atan(veh.L * geom.kappa) + K_us * (vel.vx .^ 2) .* geom.kappa;
delta_ff = max(-veh.max_steer_rad, min(veh.max_steer_rad, delta_ff));

% Residual lateral clearance to nearest track edge [m]
clear_left  = track.w_left(:)  - n_offset(:);
clear_right = track.w_right(:) + n_offset(:);
clearance   = min(clear_left, clear_right);

traj = struct();
traj.name             = name;
traj.N                = geom.N;
traj.n_offset         = n_offset(:);
traj.x                = geom.x;
traj.y                = geom.y;
traj.s                = geom.s;
traj.ds               = geom.ds;
traj.length           = geom.L_total;
traj.tx               = geom.tx;
traj.ty               = geom.ty;
traj.nx               = geom.nx;
traj.ny               = geom.ny;
traj.psi              = geom.psi;
traj.psi_wrapped      = geom.psi_wrapped;
traj.kappa            = geom.kappa;
traj.v_ceil           = vel.v_ceil;
traj.vx               = vel.vx;
traj.ax               = vel.ax;
traj.ay               = vel.ay;
traj.ax_tire          = vel.ax_tire;
traj.fc_usage         = vel.fc_usage;
traj.t                = vel.t;
traj.dt_seg           = vel.dt_seg;
traj.lap_time         = vel.lap_time;
traj.v_mean           = vel.v_mean;
traj.v_max            = vel.v_max_ach;
traj.v_min            = vel.v_min_ach;
traj.steer_cmd        = delta_ff;
traj.clearance_margin = clearance;
traj.min_clearance    = min(clearance);
traj.max_abs_kappa    = max(abs(geom.kappa));
traj.int_kappa_sq     = sum((geom.kappa .^ 2) .* geom.ds);
traj.method_info      = struct();
end
