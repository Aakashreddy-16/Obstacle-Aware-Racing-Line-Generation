function veh_report = run_vehicle_models(cfg, make_plots)
%RUN_VEHICLE_MODELS Validate Kinematic & Dynamic Bicycle models on 3 maneuvers.
%   veh_report = run_vehicle_models(cfg, make_plots) executes:
%     1. Step-Steer Maneuver (transient yaw rate & sideslip response)
%     2. Steady-State Circular Motion (radius, lateral g, & tire comparison)
%     3. Slalom Maneuver (sinusoidal steering frequency response)

if nargin < 1 || isempty(cfg)
    cfg = default_config('FSD');
end
if nargin < 2 || isempty(make_plots)
    make_plots = true;
end

veh = cfg.veh;
dt  = cfg.sim.dt;

fprintf('--- MODULE 1: Vehicle Models Validation (%s) ---\n', veh.name);

%% 1. Step-Steer Maneuver (vx = 18 m/s, step delta = 4 deg at t = 0.5 s)
t1 = (0:dt:4.0)';
delta_step = deg2rad(4.0);
u1 = zeros(numel(t1), 2);
u1(t1 >= 0.5, 1) = delta_step;
x0_1 = [0; 0; 0; 18.0; 0; 0];

sim_step_kin = simulate_bicycle('kinematic', x0_1, t1, u1, veh);
sim_step_lin = simulate_bicycle('dynamic',   x0_1, t1, u1, veh, 'linear');
sim_step_pac = simulate_bicycle('dynamic',   x0_1, t1, u1, veh, 'pacejka');

%% 2. Steady-State Circular Motion (vx = 15 m/s, ramp-and-hold steer = 5 deg)
t2 = (0:dt:12.0)';
delta_circ = deg2rad(5.0);
u2 = zeros(numel(t2), 2);
ramp_mask = t2 <= 1.0;
u2(ramp_mask, 1)  = delta_circ * (t2(ramp_mask) / 1.0);
u2(~ramp_mask, 1) = delta_circ;
x0_2 = [0; 0; 0; 15.0; 0; 0];

sim_circ_kin = simulate_bicycle('kinematic', x0_2, t2, u2, veh);
sim_circ_lin = simulate_bicycle('dynamic',   x0_2, t2, u2, veh, 'linear');
sim_circ_pac = simulate_bicycle('dynamic',   x0_2, t2, u2, veh, 'pacejka');

% Compute steady-state metrics over last 3 seconds
ss_idx = t2 >= 9.0;
ss_r_kin = mean(sim_circ_kin.r(ss_idx));
ss_r_pac = mean(sim_circ_pac.r(ss_idx));
ss_ay_pac = mean(sim_circ_pac.ay(ss_idx));
ss_R_kin = mean(sim_circ_kin.speed(ss_idx)) / max(abs(ss_r_kin), 1e-6);
ss_R_pac = mean(sim_circ_pac.speed(ss_idx)) / max(abs(ss_r_pac), 1e-6);

%% 3. Slalom Maneuver (vx = 16 m/s, 0.5 Hz sinusoidal steering, amp = 5 deg)
t3 = (0:dt:8.0)';
u3 = zeros(numel(t3), 2);
u3(:, 1) = deg2rad(5.0) * sin(2 * pi * 0.5 * t3);
x0_3 = [0; 0; 0; 16.0; 0; 0];

sim_slal_kin = simulate_bicycle('kinematic', x0_3, t3, u3, veh);
sim_slal_lin = simulate_bicycle('dynamic',   x0_3, t3, u3, veh, 'linear');
sim_slal_pac = simulate_bicycle('dynamic',   x0_3, t3, u3, veh, 'pacejka');

fprintf('  Step-Steer peak yaw rate [rad/s] -> Kin: %.3f | Dyn-Lin: %.3f | Dyn-Pacejka: %.3f\n', ...
    max(abs(sim_step_kin.r)), max(abs(sim_step_lin.r)), max(abs(sim_step_pac.r)));
fprintf('  Steady-State Circle (5 deg @ 15 m/s) -> R_kin: %.2f m | R_pac: %.2f m | ay_pac: %.2f m/s^2\n', ...
    ss_R_kin, ss_R_pac, ss_ay_pac);
fprintf('  Slalom peak lateral excursion [m] -> Kin: %.2f | Dyn-Pacejka: %.2f\n', ...
    max(abs(sim_slal_kin.Y)), max(abs(sim_slal_pac.Y)));

%% Package output report
veh_report = struct();
veh_report.step_steer    = struct('kin', sim_step_kin, 'dyn_lin', sim_step_lin, 'dyn_pac', sim_step_pac);
veh_report.steady_circle = struct('kin', sim_circ_kin, 'dyn_lin', sim_circ_lin, 'dyn_pac', sim_circ_pac, ...
                                  'R_kin', ss_R_kin, 'R_pac', ss_R_pac, 'ay_pac', ss_ay_pac);
veh_report.slalom        = struct('kin', sim_slal_kin, 'dyn_lin', sim_slal_lin, 'dyn_pac', sim_slal_pac);

if make_plots
    fig = figure('Name', 'Module 1: Vehicle Model Validation', 'Color', 'w', 'Position', [80 80 1250 760]);
    try theme(fig, 'light'); catch; end

    % Step-Steer Yaw Rate
    subplot(2, 2, 1);
    plot(t1, rad2deg(sim_step_kin.r), '--k', 'LineWidth', 1.4); hold on;
    plot(t1, rad2deg(sim_step_lin.r), '-b',  'LineWidth', 1.6);
    plot(t1, rad2deg(sim_step_pac.r), '-r',  'LineWidth', 1.6);
    grid on; xlabel('Time [s]'); ylabel('Yaw Rate [deg/s]');
    title('Step-Steer (4 deg @ 18 m/s): Yaw Rate Response');
    legend('Kinematic', 'Dynamic (Linear)', 'Dynamic (Pacejka)', 'Location', 'southeast');

    % Step-Steer Slip Angles & Sideslip
    subplot(2, 2, 2);
    plot(t1, rad2deg(sim_step_pac.alpha_f), '-b', 'LineWidth', 1.5); hold on;
    plot(t1, rad2deg(sim_step_pac.alpha_r), '-r', 'LineWidth', 1.5);
    plot(t1, rad2deg(sim_step_pac.beta),    '--k', 'LineWidth', 1.3);
    grid on; xlabel('Time [s]'); ylabel('Angle [deg]');
    title('Step-Steer: Front/Rear Slip & CG Sideslip (Pacejka)');
    legend('\alpha_f', '\alpha_r', '\beta (CG)', 'Location', 'best');

    % Steady-State Circle Path
    subplot(2, 2, 3);
    plot(sim_circ_kin.X, sim_circ_kin.Y, '--k', 'LineWidth', 1.4); hold on;
    plot(sim_circ_lin.X, sim_circ_lin.Y, '-b',  'LineWidth', 1.5);
    plot(sim_circ_pac.X, sim_circ_pac.Y, '-r',  'LineWidth', 1.6);
    axis equal; grid on; xlabel('X [m]'); ylabel('Y [m]');
    title(sprintf('Steady-State Circle (R_{kin}=%.1fm vs R_{pac}=%.1fm)', ss_R_kin, ss_R_pac));
    legend('Kinematic', 'Dynamic (Linear)', 'Dynamic (Pacejka)', 'Location', 'best');

    % Slalom Path
    subplot(2, 2, 4);
    plot(sim_slal_kin.X, sim_slal_kin.Y, '--k', 'LineWidth', 1.4); hold on;
    plot(sim_slal_lin.X, sim_slal_lin.Y, '-b',  'LineWidth', 1.5);
    plot(sim_slal_pac.X, sim_slal_pac.Y, '-r',  'LineWidth', 1.6);
    grid on; xlabel('X [m]'); ylabel('Y [m]');
    title('Slalom Maneuver (0.5 Hz @ 16 m/s): X-Y Path');
    legend('Kinematic', 'Dynamic (Linear)', 'Dynamic (Pacejka)', 'Location', 'best');

    if cfg.vis.save_figures
        fig_path = fullfile(cfg.project.root, 'results', 'figures', 'vehicle_validation.png');
        saveas(fig, fig_path);
        fprintf('  Saved figure: %s\n', fig_path);
    end
end
end
