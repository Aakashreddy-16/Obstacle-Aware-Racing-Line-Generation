function results = test_min_curvature_qp()
%TEST_MIN_CURVATURE_QP Automated unit tests for Module 4 (Min-Curvature QP).

cfg = default_config('FSD');
cfg.vis.save_figures = false;
tr = run_track_pipeline('builtin_fsd', cfg, false);

traj_cl = build_trajectory_struct('Centerline', tr.x, tr.y, zeros(tr.N, 1), tr, cfg);
traj_qp = solve_min_curvature_qp(tr, cfg);

%% Test 1: Curvature reduction & lap-time improvement
assert(traj_qp.int_kappa_sq < traj_cl.int_kappa_sq, ...
    'Min-Curvature QP failed to reduce integrated squared curvature.');
assert(traj_qp.lap_time < traj_cl.lap_time, ...
    'Min-Curvature QP should beat centerline lap time.');

%% Test 2: Track boundary & vehicle-width constraints
assert(traj_qp.min_clearance >= cfg.veh.effective_half_width - 1e-3, ...
    'Min-Curvature QP violated boundary clearance (%.3f m).', traj_qp.min_clearance);

%% Test 3: Base MATLAB fallback produces valid curvature-reduced solution
cfg_fb = cfg;
cfg_fb.toolboxes.has_optim = false;
traj_fb = solve_min_curvature_qp(tr, cfg_fb);
assert(traj_fb.int_kappa_sq < traj_cl.int_kappa_sq, 'Fallback QP failed to reduce curvature.');
assert(traj_fb.min_clearance >= cfg.veh.effective_half_width - 1e-3, 'Fallback QP violated clearance.');

results = struct('passed', true, 'lap_cl', traj_cl.lap_time, 'lap_qp', traj_qp.lap_time, 'lap_fb', traj_fb.lap_time);
fprintf('[PASS] test_min_curvature_qp\n');
end
