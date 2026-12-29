function cmp = run_raceline_comparison(track, cfg, make_plots)
%RUN_RACELINE_COMPARISON Compare Centerline, Min-Curvature QP, and Min-Time NLP.
%   cmp = run_raceline_comparison(track, cfg, make_plots) executes Modules 3,
%   4, and 5 on the supplied track and returns a structured benchmark comparing
%   lap time, path length, curvature energy, speed statistics, and clearances.

if nargin < 2 || isempty(cfg)
    cfg = default_config('FSD');
end
if nargin < 1 || isempty(track)
    track = run_track_pipeline(cfg.track.default_name, cfg, false);
end
if nargin < 3 || isempty(make_plots)
    make_plots = true;
end

fprintf('--- MODULES 4 & 5: Racing Line Optimization & Comparison (%s) ---\n', track.name);

% 1. Baseline: Centerline
traj_center = build_trajectory_struct('Centerline', track.x, track.y, zeros(track.N, 1), track, cfg);
traj_center.method_info = struct('solver', 'Track Centerline', 'used_fallback', false, 'solve_time_s', 0.0);

% 2. Module 4: Minimum-Curvature QP
traj_mincurv = solve_min_curvature_qp(track, cfg);

% 3. Module 5: Direct Minimum-Time Optimization (warm-started from Min-Curvature QP)
traj_mintime = solve_min_time_opt(track, cfg, traj_mincurv);

% Print quantitative comparison table
trajs = {traj_center, traj_mincurv, traj_mintime};
fprintf('\n  %-16s | %9s | %9s | %10s | %9s | %9s | %9s\n', ...
    'Trajectory', 'LapTime[s]', 'Length[m]', 'Int(k^2)ds', 'v_mean', 'v_max', 'MinClr[m]');
fprintf('  %s\n', repmat('-', 1, 86));
for i = 1:numel(trajs)
    tr = trajs{i};
    fprintf('  %-16s | %9.3f | %9.2f | %10.4f | %9.2f | %9.2f | %9.3f\n', ...
        tr.name, tr.lap_time, tr.length, tr.int_kappa_sq, tr.v_mean, tr.v_max, tr.min_clearance);
end

dt_mc = traj_center.lap_time - traj_mincurv.lap_time;
dt_mt = traj_center.lap_time - traj_mintime.lap_time;
fprintf('\n  Lap-Time Gain vs Centerline -> Min-Curvature QP: %.3f s (%.2f%%) | Min-Time NLP: %.3f s (%.2f%%)\n', ...
    dt_mc, 100.0 * dt_mc / traj_center.lap_time, dt_mt, 100.0 * dt_mt / traj_center.lap_time);

cmp = struct();
cmp.track        = track;
cmp.centerline   = traj_center;
cmp.min_curvature = traj_mincurv;
cmp.min_time     = traj_mintime;
cmp.summary_table = table( ...
    string({traj_center.name; traj_mincurv.name; traj_mintime.name}), ...
    [traj_center.lap_time; traj_mincurv.lap_time; traj_mintime.lap_time], ...
    [traj_center.length; traj_mincurv.length; traj_mintime.length], ...
    [traj_center.int_kappa_sq; traj_mincurv.int_kappa_sq; traj_mintime.int_kappa_sq], ...
    [traj_center.v_mean; traj_mincurv.v_mean; traj_mintime.v_mean], ...
    [traj_center.v_max; traj_mincurv.v_max; traj_mintime.v_max], ...
    [traj_center.min_clearance; traj_mincurv.min_clearance; traj_mintime.min_clearance], ...
    [max(traj_center.fc_usage); max(traj_mincurv.fc_usage); max(traj_mintime.fc_usage)], ...
    'VariableNames', {'Trajectory', 'LapTime_s', 'Length_m', 'CurvEnergy', 'Vmean_mps', 'Vmax_mps', 'MinClearance_m', 'MaxFC_Usage'} ...
);

if make_plots && exist('plot_eval1_summary', 'file') == 2
    plot_eval1_summary(cmp, cfg);
end
end
