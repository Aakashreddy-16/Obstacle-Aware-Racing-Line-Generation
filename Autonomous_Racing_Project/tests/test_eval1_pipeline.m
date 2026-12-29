function results = test_eval1_pipeline()
%TEST_EVAL1_PIPELINE End-to-end headless integration test for Module 7.

out = run_eval1_demo('builtin_fsd', 'FSD', false);

assert(out.checks.all_passed, 'One or more Eval 1 automated validation checks failed.');
assert(out.sim_sync.lap_completed, 'Synchronized Dynamic Bicycle failed to finish lap.');
assert(out.sim_sync.min_wall_margin >= 0.0, 'Simulated vehicle clipped track wall (margin=%.4f m).', out.sim_sync.min_wall_margin);
assert(exist(fullfile(out.cfg.project.root, 'results', 'data', 'eval1_results.mat'), 'file') == 2, ...
    'eval1_results.mat not saved.');
assert(exist(fullfile(out.cfg.project.root, 'results', 'evaluation', 'eval1_comparison_table.csv'), 'file') == 2, ...
    'eval1_comparison_table.csv not saved.');
assert(exist(fullfile(out.cfg.project.root, 'results', 'evaluation', 'eval1_summary.md'), 'file') == 2, ...
    'eval1_summary.md not saved.');
assert(exist(fullfile(out.cfg.project.root, 'results', 'figures', 'eval1_trajectories_comparison.png'), 'file') == 2, ...
    'eval1_trajectories_comparison.png not saved.');
assert(exist(fullfile(out.cfg.project.root, 'results', 'figures', 'eval1_2d_animation_snapshot.png'), 'file') == 2, ...
    'eval1_2d_animation_snapshot.png not saved.');
close all;

results = struct('passed', true, 'lap_time_mt', out.comparison.min_time.lap_time, ...
    'rms_cte', out.sim_sync.rms_cte_m);
fprintf('[PASS] test_eval1_pipeline\n');
end
