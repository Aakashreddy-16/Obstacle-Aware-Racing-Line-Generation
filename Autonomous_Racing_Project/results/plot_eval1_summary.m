function plot_eval1_summary(cmp, cfg, sim_mt)
%PLOT_EVAL1_SUMMARY Generate publication-quality Evaluation 1 comparison figures.
%   plot_eval1_summary(cmp, cfg, sim_mt)

if nargin < 3
    sim_mt = [];
end

track = cmp.track;
tc = cmp.centerline;
tm = cmp.min_curvature;
tt = cmp.min_time;
fig_dir = fullfile(cfg.project.root, 'results', 'figures');

%% Figure 1: Trajectory Overlay & Speed Heatmap
fig1 = figure('Name', 'Eval 1: Racing Line Comparison', 'Color', 'w', 'Position', [60 60 1280 620]);
try theme(fig1, 'light'); catch; end

subplot(1, 2, 1);
plot([track.x_left; track.x_left(1)],   [track.y_left; track.y_left(1)],   '-k', 'LineWidth', 1.6); hold on;
plot([track.x_right; track.x_right(1)], [track.y_right; track.y_right(1)], '-k', 'LineWidth', 1.6);
plot([tc.x; tc.x(1)], [tc.y; tc.y(1)], '--', 'Color', [0.5 0.5 0.5], 'LineWidth', 1.2);
plot([tm.x; tm.x(1)], [tm.y; tm.y(1)], '-b', 'LineWidth', 1.6);
plot([tt.x; tt.x(1)], [tt.y; tt.y(1)], '-r', 'LineWidth', 1.8);
plot([track.x_right(1), track.x_left(1)], [track.y_right(1), track.y_left(1)], '-g', 'LineWidth', 2.4);
axis equal; grid on; xlabel('X [m]'); ylabel('Y [m]');
title(sprintf('%s — Optimal Racing Lines', track.name));
legend('Left Boundary', 'Right Boundary', ...
       sprintf('Centerline (%.2f s)', tc.lap_time), ...
       sprintf('Min-Curvature QP (%.2f s)', tm.lap_time), ...
       sprintf('Min-Time NLP (%.2f s)', tt.lap_time), ...
       'Start/Finish', 'Location', 'best');

subplot(1, 2, 2);
plot([track.x_left; track.x_left(1)],   [track.y_left; track.y_left(1)],   '-k', 'LineWidth', 1.3); hold on;
plot([track.x_right; track.x_right(1)], [track.y_right; track.y_right(1)], '-k', 'LineWidth', 1.3);
scatter(tt.x, tt.y, 18, tt.vx * 3.6, 'filled');
if ~isempty(sim_mt)
    plot(sim_mt.X, sim_mt.Y, '--k', 'LineWidth', 1.1);
end
colormap(parula);
cb = colorbar; cb.Label.String = 'Speed [km/h]';
axis equal; grid on; xlabel('X [m]'); ylabel('Y [m]');
title(sprintf('Min-Time Speed Map (v_{max}=%.1f km/h)', tt.v_max * 3.6));

if cfg.vis.save_figures
    saveas(fig1, fullfile(fig_dir, 'eval1_trajectories_comparison.png'));
end

%% Figure 2: Speed, Curvature, & Friction-Circle Usage
fig2 = figure('Name', 'Eval 1: Speed & Curvature Profiles', 'Color', 'w', 'Position', [90 90 1240 720]);
try theme(fig2, 'light'); catch; end

subplot(3, 1, 1);
plot(tc.s / tc.length * 100, tc.vx * 3.6, '--', 'Color', [0.5 0.5 0.5], 'LineWidth', 1.3); hold on;
plot(tm.s / tm.length * 100, tm.vx * 3.6, '-b', 'LineWidth', 1.5);
plot(tt.s / tt.length * 100, tt.vx * 3.6, '-r', 'LineWidth', 1.7);
grid on; ylabel('Speed [km/h]');
title('Velocity, Curvature, and Acceleration Comparison Along Normalized Lap (%)');
legend('Centerline', 'Min-Curvature QP', 'Min-Time NLP', 'Location', 'best');

subplot(3, 1, 2);
plot(tc.s / tc.length * 100, tc.kappa, '--', 'Color', [0.5 0.5 0.5], 'LineWidth', 1.2); hold on;
plot(tm.s / tm.length * 100, tm.kappa, '-b', 'LineWidth', 1.4);
plot(tt.s / tt.length * 100, tt.kappa, '-r', 'LineWidth', 1.5);
grid on; ylabel('Curvature \kappa [1/m]');

subplot(3, 1, 3);
plot(tt.s / tt.length * 100, tt.ax / cfg.veh.g, '-b', 'LineWidth', 1.4); hold on;
plot(tt.s / tt.length * 100, tt.ay / cfg.veh.g, '-r', 'LineWidth', 1.4);
plot(tt.s / tt.length * 100, tt.fc_usage,       ':k', 'LineWidth', 1.2);
grid on; xlabel('Lap Progress [%]'); ylabel('Accel [g] / FC Ratio');
legend('a_x [g] (Min-Time)', 'a_y [g] (Min-Time)', 'Friction Circle Ratio', 'Location', 'best');

if cfg.vis.save_figures
    saveas(fig2, fullfile(fig_dir, 'eval1_speed_curvature_profiles.png'));
end

%% Figure 3: Lap-Time Bars & g-g Friction Circle Diagram
fig3 = figure('Name', 'Eval 1: Metrics & g-g Diagram', 'Color', 'w', 'Position', [120 120 1160 500]);
try theme(fig3, 'light'); catch; end

subplot(1, 2, 1);
lap_times = [tc.lap_time, tm.lap_time, tt.lap_time];
b = bar(categorical({'Centerline', 'Min-Curvature QP', 'Min-Time NLP'}), lap_times, 0.55);
b.FaceColor = 'flat';
b.CData = [0.55 0.58 0.62; 0.17 0.36 0.52; 0.80 0.22 0.20];
grid on; ylabel('Predicted Lap Time [s]');
title('Lap Time Comparison');
for k = 1:3
    text(k, lap_times(k) + 0.35, sprintf('%.2f s', lap_times(k)), ...
        'HorizontalAlignment', 'center', 'FontWeight', 'bold');
end
ylim([0, max(lap_times) * 1.15]);

subplot(1, 2, 2);
th = linspace(0, 2*pi, 120);
plot(cfg.veh.mu * cos(th), cfg.veh.mu * sin(th), '--k', 'LineWidth', 1.3); hold on;
plot(tc.ay / cfg.veh.g, tc.ax / cfg.veh.g, '.', 'Color', [0.55 0.55 0.55], 'MarkerSize', 7);
plot(tm.ay / cfg.veh.g, tm.ax / cfg.veh.g, 'ob', 'MarkerSize', 4);
plot(tt.ay / cfg.veh.g, tt.ax / cfg.veh.g, '.r', 'MarkerSize', 9);
if ~isempty(sim_mt)
    plot(sim_mt.ay / cfg.veh.g, sim_mt.ax / cfg.veh.g, '+g', 'MarkerSize', 3);
    legend('\mu g (Static)', 'Centerline', 'Min-Curvature QP', 'Min-Time NLP', 'Tracked (Pacejka)', 'Location', 'best');
else
    legend('\mu g (Static)', 'Centerline', 'Min-Curvature QP', 'Min-Time NLP', 'Location', 'best');
end
axis equal; grid on;
xlabel('Lateral Acceleration a_y [g]');
ylabel('Longitudinal Acceleration a_x [g]');
title('g-g Friction Circle Utilization');

if cfg.vis.save_figures
    saveas(fig3, fullfile(fig_dir, 'eval1_laptime_and_gg.png'));
end
end
