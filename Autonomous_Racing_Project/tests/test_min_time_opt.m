function results = test_min_time_opt()
%TEST_MIN_TIME_OPT Automated unit tests for Module 5 (Direct Minimum-Time NLP).

cfg = default_config('FSD');
cfg.vis.save_figures = false;
tr = run_track_pipeline('builtin_fsd', cfg, false);

traj_cl = build_trajectory_struct('Centerline', tr.x, tr.y, zeros(tr.N, 1), tr, cfg);
traj_mc = solve_min_curvature_qp(tr, cfg);
traj_mt = solve_min_time_opt(tr, cfg, traj_mc);

%% Test 1: True minimum-time beats centerline & is competitive with/faster than Min-Curvature
assert(traj_mt.lap_time < traj_cl.lap_time, ...
    'Min-Time NLP failed to beat centerline lap time.');
assert(traj_mt.lap_time <= traj_mc.lap_time + 0.05, ...
    'Min-Time NLP unexpectedly slower than Min-Curvature QP (%.3f vs %.3f).', ...
    traj_mt.lap_time, traj_mc.lap_time);

%% Test 2: Track boundary & friction circle satisfaction
assert(traj_mt.min_clearance >= cfg.veh.effective_half_width - 1e-3, ...
    'Min-Time NLP violated track boundaries (%.3f m).', traj_mt.min_clearance);
assert(max(traj_mt.fc_usage) <= 1.03, ...
    'Min-Time NLP violated friction circle (%.3f).', max(traj_mt.fc_usage));

%% Test 3: Base MATLAB fallback executes cleanly
cfg_fb = cfg;
cfg_fb.toolboxes.has_optim = false;
cfg_fb.opt.mintime_fallback_iters = 1;
traj_mt_fb = solve_min_time_opt(tr, cfg_fb, traj_mc);
assert(traj_mt_fb.lap_time <= traj_mc.lap_time + 0.05, 'Fallback Min-Time degraded solution.');
assert(traj_mt_fb.min_clearance >= cfg.veh.effective_half_width - 1e-3, 'Fallback violated clearance.');

results = struct('passed', true, 'lap_mt', traj_mt.lap_time, 'lap_mc', traj_mc.lap_time);
fprintf('[PASS] test_min_time_opt\n');
end
