function cfg = default_config(preset)
%DEFAULT_CONFIG Return unified configuration and SI vehicle parameters.
%   cfg = default_config() returns Formula Student Driverless ('FSD')
%   defaults.
%   cfg = default_config(preset) selects 'FSD' or 'GT'.

if nargin < 1 || isempty(preset)
    preset = 'FSD';
end

project_root = setup_project_paths();

cfg = struct();
cfg.project.root       = project_root;
cfg.project.preset     = upper(preset);
cfg.project.eval_phase = 1;

%% Vehicle Parameters (strict SI units: kg, m, s, rad, N, W)
veh = struct();
veh.g       = 9.81;   % Gravitational acceleration [m/s^2]
veh.rho_air = 1.225;  % Air density [kg/m^3]

switch upper(preset)
    case 'FSD'
        veh.name              = 'Formula Student Driverless';
        veh.mass              = 260.0;        % Total mass [kg]
        veh.Iz                = 145.0;        % Yaw inertia [kg*m^2]
        veh.lf                = 0.82;         % CG to front axle [m] (52% rear static bias)
        veh.lr                = 0.76;         % CG to rear axle [m]
        veh.L                 = veh.lf + veh.lr; % Wheelbase [m]
        veh.width             = 1.40;         % Overall vehicle width [m]
        veh.length            = 2.85;         % Overall vehicle length [m]
        veh.track_width_axle  = 1.22;         % Axle track width [m]
        veh.cg_height         = 0.28;         % CG height [m]
        veh.mu                = 1.35;         % Tire-road friction coeff [-]
        veh.Cf                = 36000.0;      % Front axle cornering stiffness [N/rad]
        veh.Cr                = 46000.0;      % Rear axle cornering stiffness [N/rad]
        veh.pacejka_C         = 1.30;         % Pacejka shape factor C [-]
        veh.pacejka_E         = 0.15;         % Pacejka curvature factor E [-]
        veh.max_steer_rad     = deg2rad(28);  % Max front wheel steer angle [rad]
        veh.max_steer_rate    = deg2rad(150); % Max steer rate [rad/s]
        veh.CdA               = 0.85;         % Aerodynamic drag area [m^2]
        veh.ClA               = 1.60;         % Aerodynamic downforce area [m^2]
        veh.use_aero          = true;         % Include aero drag & downforce
        veh.Crr               = 0.015;        % Rolling resistance coeff [-]
        veh.P_max             = 80000.0;      % Peak drivetrain power [W]
        veh.ax_accel_max      = 10.5;         % Max traction acceleration [m/s^2]
        veh.ax_brake_max      = 14.5;         % Max braking deceleration [m/s^2]
        veh.v_max             = 36.0;         % Top speed [m/s] (~130 km/h)
        veh.v_min             = 3.0;          % Minimum speed floor [m/s]
        veh.safety_margin     = 0.35;         % Boundary safety buffer [m]

    case 'GT'
        veh.name              = 'GT Race Car';
        veh.mass              = 1250.0;       % Total mass [kg]
        veh.Iz                = 1850.0;       % Yaw inertia [kg*m^2]
        veh.lf                = 1.42;         % CG to front axle [m] (52% rear static bias)
        veh.lr                = 1.33;         % CG to rear axle [m]
        veh.L                 = veh.lf + veh.lr; % Wheelbase [m]
        veh.width             = 1.95;         % Overall vehicle width [m]
        veh.length            = 4.55;         % Overall vehicle length [m]
        veh.track_width_axle  = 1.66;         % Axle track width [m]
        veh.cg_height         = 0.42;         % CG height [m]
        veh.mu                = 1.45;         % Tire-road friction coeff [-]
        veh.Cf                = 115000.0;     % Front axle cornering stiffness [N/rad]
        veh.Cr                = 135000.0;     % Rear axle cornering stiffness [N/rad]
        veh.pacejka_C         = 1.30;         % Pacejka shape factor C [-]
        veh.pacejka_E         = 0.15;         % Pacejka curvature factor E [-]
        veh.max_steer_rad     = deg2rad(25);  % Max front wheel steer angle [rad]
        veh.max_steer_rate    = deg2rad(120); % Max steer rate [rad/s]
        veh.CdA               = 0.92;         % Aerodynamic drag area [m^2]
        veh.ClA               = 2.80;         % Aerodynamic downforce area [m^2]
        veh.use_aero          = true;         % Include aero drag & downforce
        veh.Crr               = 0.015;        % Rolling resistance coeff [-]
        veh.P_max             = 380000.0;     % Peak drivetrain power [W]
        veh.ax_accel_max      = 11.0;         % Max traction acceleration [m/s^2]
        veh.ax_brake_max      = 15.5;         % Max braking deceleration [m/s^2]
        veh.v_max             = 75.0;         % Top speed [m/s] (~270 km/h)
        veh.v_min             = 5.0;          % Minimum speed floor [m/s]
        veh.safety_margin     = 0.35;         % Boundary safety buffer [m]

    otherwise
        error('default_config:UnknownPreset', 'Unknown vehicle preset "%s". Use ''FSD'' or ''GT''.', preset);
end

veh.effective_half_width = 0.5 * veh.width + veh.safety_margin;
cfg.veh = veh;

%% Track Processing Settings
cfg.track = struct();
cfg.track.default_name       = 'builtin_fsd';
cfg.track.n_points           = 300;   % Closed-loop uniform arc-length samples
cfg.track.spline_dense_mult  = 10;    % Oversampling multiplier for arc-length integration
cfg.track.min_clearance_tol  = 0.10;  % Minimum residual width beyond car+margin [m]

%% Optimization Settings
cfg.opt = struct();
% Minimum-Curvature QP
cfg.opt.qp_max_iter          = 8;
cfg.opt.qp_tol               = 1e-4;
cfg.opt.qp_step_damping      = 0.85;
cfg.opt.qp_reg               = 1e-4;
cfg.opt.qp_fallback_max_iter = 3500;

% Minimum-Time NLP (smooth periodic spline basis + collocated speed profile)
cfg.opt.mintime_n_nodes      = 150;
cfg.opt.mintime_n_knots      = 54;
cfg.opt.mintime_max_iter     = 200;
cfg.opt.mintime_max_fevals   = 40000;
cfg.opt.mintime_smooth_reg   = 1.5e-3;
cfg.opt.mintime_fc_eps       = 0.05;
cfg.opt.mintime_fallback_iters = 2;

% Velocity Profile
cfg.opt.vel_conv_tol         = 1e-4;

%% Simulation & Tracking Synchronization
cfg.sim = struct();
cfg.sim.dt                   = 0.02;      % Integration / animation timestep [s]
cfg.sim.tire_model           = 'pacejka'; % 'linear' or 'pacejka'
cfg.sim.speed_safety_factor  = 0.87;      % Margin for 2-axle dynamic load transfer
cfg.sim.stanley_gain         = 4.2;       % Front-axle Stanley cross-track gain
cfg.sim.stanley_soft         = 2.0;       % Velocity softening constant [m/s]
cfg.sim.yaw_damp             = 0.12;      % Yaw-rate error damping gain [s]

%% Visualization & Output Settings
cfg.vis = struct();
cfg.vis.animate              = true;
cfg.vis.playback_speed       = 2.0;       % Real-time multiplier (2.0 = 2x speed)
cfg.vis.fps                  = 25;
cfg.vis.save_figures         = true;
cfg.vis.save_data            = true;
cfg.vis.headless             = false;

%% Toolbox Capabilities
cfg.toolboxes = check_toolboxes(false);
end
