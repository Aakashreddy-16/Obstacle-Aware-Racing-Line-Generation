function animate_racing_line(cmp, sim, cfg, save_snapshot)
%ANIMATE_RACING_LINE Interactive 2D racing animation synchronized to vehicle states.
%   animate_racing_line(cmp, sim, cfg, save_snapshot)
%
%   Displays:
%     - Track asphalt corridor, left/right limits, centerline, start/finish
%     - Centerline, Min-Curvature QP, and Min-Time NLP trajectory overlays
%     - Speed-colored driven trajectory trail
%     - Oriented vehicle footprint + 4 wheels (front wheels steer by delta)
%     - Vehicle heading & steering direction vectors
%     - Live speed, lap time, g-g friction circle dot, & synchronized speed trace

if nargin < 3 || isempty(cfg)
    cfg = default_config('FSD');
end
if nargin < 4 || isempty(save_snapshot)
    save_snapshot = true;
end

track = cmp.track;
tc = cmp.centerline;
tm = cmp.min_curvature;
tt = cmp.min_time;
veh = cfg.veh;

fig = figure('Name', 'Eval 1: Real-Time 2D Autonomous Racing Simulation', ...
    'Color', 'w', 'Position', [50 50 1320 740]);
try theme(fig, 'light'); catch; end

%% Left Panel: 2D Circuit, Footprint, Steering, & Speed Trail
ax_map = subplot('Position', [0.05 0.09 0.56 0.84]);
hold(ax_map, 'on');

% Shaded track asphalt surface between closed outer/inner bounds
xl_c = [track.x_left; track.x_left(1)];
yl_c = [track.y_left; track.y_left(1)];
xr_c = [track.x_right; track.x_right(1)];
yr_c = [track.y_right; track.y_right(1)];
fill(ax_map, [xl_c; flipud(xr_c)], [yl_c; flipud(yr_c)], [0.91 0.92 0.94], ...
    'EdgeColor', 'none', 'HandleVisibility', 'off');

plot(ax_map, xl_c, yl_c, '-k', 'LineWidth', 1.8);
plot(ax_map, xr_c, yr_c, '-k', 'LineWidth', 1.8);
plot(ax_map, [tc.x; tc.x(1)], [tc.y; tc.y(1)], '--', 'Color', [0.55 0.55 0.55], 'LineWidth', 1.1);
plot(ax_map, [tm.x; tm.x(1)], [tm.y; tm.y(1)], '-.', 'Color', [0.15 0.45 0.85], 'LineWidth', 1.2);
plot(ax_map, [tt.x; tt.x(1)], [tt.y; tt.y(1)], ':',  'Color', [0.85 0.25 0.15], 'LineWidth', 1.3);
plot(ax_map, [track.x_right(1), track.x_left(1)], [track.y_right(1), track.y_left(1)], '-g', 'LineWidth', 2.6);

% Pre-create dynamic graphics handles
h_trail = scatter(ax_map, sim.X(1), sim.Y(1), 14, sim.speed(1)*3.6, 'filled');
colormap(ax_map, parula);
try clim(ax_map, [0, veh.v_max * 3.6]); catch; caxis(ax_map, [0, veh.v_max * 3.6]); end
cb = colorbar(ax_map, 'Location', 'southoutside');
cb.Label.String = 'Driven Speed [km/h]';

% Car body & 4 tires
h_car = patch(ax_map, 'XData', zeros(4,1), 'YData', zeros(4,1), ...
    'FaceColor', [0.12 0.35 0.68], 'EdgeColor', 'k', 'LineWidth', 1.4);
h_wheels = gobjects(4, 1);
for w = 1:4
    h_wheels(w) = patch(ax_map, 'XData', zeros(4,1), 'YData', zeros(4,1), ...
        'FaceColor', [0.1 0.1 0.1], 'EdgeColor', 'k', 'HandleVisibility', 'off');
end
h_head_vec  = quiver(ax_map, sim.X(1), sim.Y(1), 1, 0, 0, 'r', 'LineWidth', 2.0, 'MaxHeadSize', 0.9);
h_steer_vec = quiver(ax_map, sim.X(1), sim.Y(1), 1, 0, 0, 'g', 'LineWidth', 1.8, 'MaxHeadSize', 0.9);

axis(ax_map, 'equal');
grid(ax_map, 'on');
xlabel(ax_map, 'X [m]'); ylabel(ax_map, 'Y [m]');
title(ax_map, sprintf('%s — Dynamic Bicycle Closed-Loop Playback (%s)', track.name, sim.traj_name));
legend(ax_map, {'Left Bound', 'Right Bound', 'Centerline', 'Min-Curvature QP', ...
    'Min-Time NLP', 'Start/Finish', 'Speed Trail', 'Vehicle', 'Heading', 'Steering'}, ...
    'Location', 'northeast', 'FontSize', 8);

%% Right Top Panel: Live Telemetry & Lap Comparison Scorecard
ax_tel = subplot('Position', [0.66 0.68 0.31 0.25]);
axis(ax_tel, 'off');
h_tel_text = text(ax_tel, 0.02, 0.95, '', 'VerticalAlignment', 'top', ...
    'FontName', 'FixedWidth', 'FontSize', 9.2, 'Color', [0.08 0.12 0.20]);

%% Right Middle Panel: Live g-g Friction Circle Diagram
ax_gg = subplot('Position', [0.68 0.36 0.27 0.27]);
th = linspace(0, 2*pi, 100);
plot(ax_gg, veh.mu * cos(th), veh.mu * sin(th), '--k', 'LineWidth', 1.2); hold(ax_gg, 'on');
h_gg_trail = plot(ax_gg, sim.ay(1)/veh.g, sim.ax(1)/veh.g, '-', 'Color', [0.7 0.8 0.95], 'LineWidth', 1.0);
h_gg_dot   = plot(ax_gg, sim.ay(1)/veh.g, sim.ax(1)/veh.g, 'ro', 'MarkerFaceColor', 'r', 'MarkerSize', 8);
axis(ax_gg, 'equal'); grid(ax_gg, 'on');
xlim(ax_gg, [-veh.mu*1.25, veh.mu*1.25]);
ylim(ax_gg, [-veh.mu*1.25, veh.mu*1.25]);
xlabel(ax_gg, 'a_y [g]'); ylabel(ax_gg, 'a_x [g]');
title(ax_gg, 'Live g-g Friction Circle');

%% Right Bottom Panel: Synchronized Speed Trace vs. Distance
ax_spd = subplot('Position', [0.66 0.09 0.31 0.20]);
plot(ax_spd, tt.s, tt.vx * 3.6, '--r', 'LineWidth', 1.1); hold(ax_spd, 'on');
plot(ax_spd, tm.s, tm.vx * 3.6, '-.b', 'LineWidth', 1.0);
h_spd_trail = plot(ax_spd, sim.s_prog(1), sim.speed(1)*3.6, '-k', 'LineWidth', 1.7);
h_spd_dot   = plot(ax_spd, sim.s_prog(1), sim.speed(1)*3.6, 'ko', 'MarkerFaceColor', 'g', 'MarkerSize', 7);
grid(ax_spd, 'on');
xlim(ax_spd, [0, max(tt.length, sim.s_prog(end))]);
ylim(ax_spd, [0, veh.v_max * 3.8]);
xlabel(ax_spd, 'Distance s [m]'); ylabel(ax_spd, 'Speed [km/h]');
title(ax_spd, 'Live vs. Reference Speed Profile');
legend(ax_spd, 'Min-Time Ref', 'Min-Curv Ref', 'Simulated', 'Location', 'southeast', 'FontSize', 7.5);

%% Animation Loop (or single-frame render in headless mode)
n_frames = numel(sim.t);
step_skip = max(1, round((1.0 / cfg.vis.fps) * cfg.vis.playback_speed / cfg.sim.dt));

if ~cfg.vis.animate || cfg.vis.headless
    frame_indices = n_frames;
else
    frame_indices = [1:step_skip:n_frames, n_frames];
    frame_indices = unique(frame_indices, 'stable');
end

% Footprint dimensions (scaled slightly for visual clarity on 500 m track)
vis_scale = max(1.0, track.L_total / 240.0);
car_L = veh.length * vis_scale * 0.9;
car_W = veh.width  * vis_scale * 0.9;
wheel_L = 0.65 * vis_scale;
wheel_W = 0.28 * vis_scale;
lf_v = (veh.lf / veh.L) * car_L * 0.85;
lr_v = (veh.lr / veh.L) * car_L * 0.85;
tw_v = 0.52 * car_W;

for k = frame_indices
    if ~ishandle(fig)
        break;
    end

    Xk   = sim.X(k);
    Yk   = sim.Y(k);
    psik = sim.psi(k);
    delk = sim.delta(k);

    % Update trail & telemetry plots
    set(h_trail, 'XData', sim.X(1:k), 'YData', sim.Y(1:k), 'CData', sim.speed(1:k) * 3.6);
    set(h_gg_trail, 'XData', sim.ay(1:k)/veh.g, 'YData', sim.ax(1:k)/veh.g);
    set(h_gg_dot,   'XData', sim.ay(k)/veh.g,   'YData', sim.ax(k)/veh.g);
    set(h_spd_trail, 'XData', sim.s_prog(1:k),  'YData', sim.speed(1:k)*3.6);
    set(h_spd_dot,   'XData', sim.s_prog(k),    'YData', sim.speed(k)*3.6);

    % Update oriented chassis polygon
    [cx, cy] = rect_poly(Xk, Yk, psik, car_L, car_W);
    set(h_car, 'XData', cx, 'YData', cy);

    % Update 4 wheels (FL, FR steered by delk; RL, RR fixed to psi)
    R_body = [cos(psik), -sin(psik); sin(psik), cos(psik)];
    w_offsets = [ ...
        lf_v,  tw_v, psik + delk; ...
        lf_v, -tw_v, psik + delk; ...
       -lr_v,  tw_v, psik; ...
       -lr_v, -tw_v, psik ...
    ];
    for w = 1:4
        w_pos = [Xk; Yk] + R_body * w_offsets(w, 1:2)';
        [wx, wy] = rect_poly(w_pos(1), w_pos(2), w_offsets(w, 3), wheel_L, wheel_W);
        set(h_wheels(w), 'XData', wx, 'YData', wy);
    end

    % Update heading & steering vectors
    vec_len = 3.5 * vis_scale;
    set(h_head_vec, 'XData', Xk, 'YData', Yk, ...
        'UData', vec_len * cos(psik), 'VData', vec_len * sin(psik));
    front_ctr = [Xk; Yk] + R_body * [lf_v; 0];
    set(h_steer_vec, 'XData', front_ctr(1), 'YData', front_ctr(2), ...
        'UData', 0.85 * vec_len * cos(psik + delk), 'VData', 0.85 * vec_len * sin(psik + delk));

    % Update telemetry HUD
    tel_str = sprintf([ ...
        'LIVE TELEMETRY (%s)\n' ...
        '------------------------------------\n' ...
        'Time / Planned : %5.2f s / %5.2f s\n' ...
        'Speed          : %5.1f km/h (%4.1f m/s)\n' ...
        'Long / Lat Acc : %+5.2f g / %+5.2f g\n' ...
        'Steer Angle    : %+5.1f deg\n' ...
        'Cross-Track Er : %+5.2f m (RMS %.2f m)\n' ...
        '------------------------------------\n' ...
        'LAP BENCHMARK  | Center: %5.2f s\n' ...
        '  MinCurv: %5.2f s | MinTime: %5.2f s'], ...
        sim.traj_name, sim.t(k), sim.lap_time_planned, ...
        sim.speed(k)*3.6, sim.speed(k), ...
        sim.ax(k)/veh.g, sim.ay(k)/veh.g, ...
        rad2deg(delk), sim.cte(k), sim.rms_cte_m, ...
        tc.lap_time, tm.lap_time, tt.lap_time);
    set(h_tel_text, 'String', tel_str);

    drawnow limitrate;
    if cfg.vis.animate && ~cfg.vis.headless && k < n_frames
        pause(0.015);
    end
end

if save_snapshot && cfg.vis.save_figures && ishandle(fig)
    snap_path = fullfile(cfg.project.root, 'results', 'figures', 'eval1_2d_animation_snapshot.png');
    saveas(fig, snap_path);
    fprintf('  Saved animation snapshot: %s\n', snap_path);
end
end

function [px, py] = rect_poly(xc, yc, theta, L, W)
hl = 0.5 * L;
hw = 0.5 * W;
corners_local = [hl, -hl, -hl, hl; hw, hw, -hw, -hw];
R = [cos(theta), -sin(theta); sin(theta), cos(theta)];
corners_world = R * corners_local + [xc; yc];
px = corners_world(1, :)';
py = corners_world(2, :)';
end
