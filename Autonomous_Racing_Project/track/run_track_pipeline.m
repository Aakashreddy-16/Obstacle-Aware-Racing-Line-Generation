function track = run_track_pipeline(track_source, cfg, make_plots)
%RUN_TRACK_PIPELINE End-to-end Module 2 runner: load, smooth, and validate track.
%   track = run_track_pipeline(track_source, cfg, make_plots)

if nargin < 2 || isempty(cfg)
    cfg = default_config('FSD');
end
if nargin < 1 || isempty(track_source)
    track_source = cfg.track.default_name;
end
if nargin < 3 || isempty(make_plots)
    make_plots = true;
end

raw_track = load_track(track_source, cfg);
track     = process_track(raw_track, cfg);
v         = track.validation;

fprintf('--- MODULE 2: Track Processing (%s) ---\n', track.name);
fprintf('  Source: %s | N = %d nodes | Length = %.2f m | ds = %.3f m\n', ...
    track.source_type, track.N, track.L_total, track.ds);
fprintf('  Min Half-Width: %.2f m (Req >= %.2f m) | Max |kappa|: %.4f 1/m (R_min = %.2f m)\n', ...
    v.min_half_width, v.required_half_w, v.max_abs_kappa, v.min_radius_m);
fprintf('  Width Valid: %d | No Pinch: %d (L=%.3f, R=%.3f) | Seam ds err: %.2e m\n', ...
    v.width_valid, v.no_pinch, v.pinch_left_min, v.pinch_right_min, v.seam_pos_gap);

if make_plots
    fig = figure('Name', ['Module 2: Track Pipeline - ' track.name], 'Color', 'w', 'Position', [100 100 1200 560]);
    try theme(fig, 'light'); catch; end

    subplot(1, 2, 1);
    plot([track.x; track.x(1)], [track.y; track.y(1)], '--b', 'LineWidth', 1.2); hold on;
    plot([track.x_left; track.x_left(1)], [track.y_left; track.y_left(1)], '-k', 'LineWidth', 1.6);
    plot([track.x_right; track.x_right(1)], [track.y_right; track.y_right(1)], '-k', 'LineWidth', 1.6);
    plot([track.x_right(1), track.x_left(1)], [track.y_right(1), track.y_left(1)], '-r', 'LineWidth', 2.2);
    quiver(track.x(1), track.y(1), track.tx(1)*6, track.ty(1)*6, 0, 'r', 'LineWidth', 1.8, 'MaxHeadSize', 0.8);
    axis equal; grid on; xlabel('X [m]'); ylabel('Y [m]');
    title(sprintf('%s (L = %.1f m)', track.name, track.L_total));
    legend('Centerline', 'Left Bound', 'Right Bound', 'Start/Finish', 'Location', 'best');

    subplot(2, 2, 2);
    plot(track.s, track.kappa, '-b', 'LineWidth', 1.5);
    grid on; xlabel('Arc Length s [m]'); ylabel('\kappa [1/m]');
    title('Signed Centerline Curvature \kappa(s)');

    subplot(2, 2, 4);
    plot(track.s, rad2deg(track.psi_wrapped), '-g', 'LineWidth', 1.4); hold on;
    plot(track.s, track.w_left, '--k', 'LineWidth', 1.1);
    plot(track.s, -track.w_right, ':k', 'LineWidth', 1.1);
    grid on; xlabel('Arc Length s [m]'); ylabel('Heading [deg] / Half-Width [m]');
    title('Wrapped Heading & Track Half-Widths');
    legend('Heading \psi [deg]', 'w_{left} [m]', '-w_{right} [m]', 'Location', 'best');

    if cfg.vis.save_figures
        fig_path = fullfile(cfg.project.root, 'results', 'figures', 'track_validation.png');
        saveas(fig, fig_path);
        fprintf('  Saved figure: %s\n', fig_path);
    end
end
end
