function vel = run_velocity_profile(track, cfg, make_plots)
%RUN_VELOCITY_PROFILE Module 3 runner: compute and plot centerline velocity profile.
%   vel = run_velocity_profile(track, cfg, make_plots)

if nargin < 2 || isempty(cfg)
    cfg = default_config('FSD');
end
if nargin < 1 || isempty(track)
    track = run_track_pipeline(cfg.track.default_name, cfg, false);
end
if nargin < 3 || isempty(make_plots)
    make_plots = true;
end

vel = compute_velocity_profile(track.x, track.y, cfg.veh, cfg.opt);

fprintf('--- MODULE 3: Velocity Profile (%s Centerline) ---\n', track.name);
fprintf('  Lap Time: %.3f s | v_min: %.2f m/s | v_max: %.2f m/s | v_mean: %.2f m/s\n', ...
    vel.lap_time, vel.v_min_ach, vel.v_max_ach, vel.v_mean);
fprintf('  Max |ay|: %.2f m/s^2 | Max Friction-Circle Usage: %.3f\n', ...
    max(abs(vel.ay)), max(vel.fc_usage));

if make_plots
    fig = figure('Name', 'Module 3: Centerline Velocity Profile', 'Color', 'w', 'Position', [100 100 1180 620]);
    try theme(fig, 'light'); catch; end

    subplot(2, 1, 1);
    plot(vel.s, vel.v_ceil * 3.6, '--r', 'LineWidth', 1.2); hold on;
    plot(vel.s, vel.vx * 3.6,     '-b',  'LineWidth', 1.8);
    grid on; xlabel('Arc Length s [m]'); ylabel('Speed [km/h]');
    title(sprintf('%s Centerline Velocity Profile (Lap Time = %.2f s)', track.name, vel.lap_time));
    legend('Cornering Ceiling', 'Feasible Fwd/Bwd Profile', 'Location', 'best');

    subplot(2, 1, 2);
    plot(vel.s, vel.ax / cfg.veh.g, '-b', 'LineWidth', 1.4); hold on;
    plot(vel.s, vel.ay / cfg.veh.g, '-r', 'LineWidth', 1.4);
    plot(vel.s, vel.fc_usage,       ':k', 'LineWidth', 1.3);
    grid on; xlabel('Arc Length s [m]'); ylabel('Accel [g] / FC Ratio');
    title('Longitudinal/Lateral Acceleration & Friction-Circle Utilization');
    legend('a_x [g]', 'a_y [g]', 'Friction Circle Ratio', 'Location', 'best');

    if cfg.vis.save_figures
        fig_path = fullfile(cfg.project.root, 'results', 'figures', 'velocity_profile_centerline.png');
        saveas(fig, fig_path);
        fprintf('  Saved figure: %s\n', fig_path);
    end
end
end
