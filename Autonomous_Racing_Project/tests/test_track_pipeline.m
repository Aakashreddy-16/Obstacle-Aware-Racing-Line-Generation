function results = test_track_pipeline()
%TEST_TRACK_PIPELINE Automated unit tests for Module 2 (/track).

cfg = default_config('FSD');
cfg.vis.save_figures = false;

%% Test 1: Periodic spline exact curvature on circle R = 25 m
R = 25.0;
n_k = 40;
th = linspace(0, 2*pi, n_k + 1)';
th(end) = [];
L = 2 * pi * R;
s_k = R * th;
s_q = linspace(0, L, 201)';
s_q(end) = [];
[~, dx, ddx] = periodic_cubic_spline(s_k, R * cos(th), L, s_q);
[~, dy, ddy] = periodic_cubic_spline(s_k, R * sin(th), L, s_q);
k_est = (dx .* ddy - dy .* ddx) ./ ((dx.^2 + dy.^2).^1.5);
assert(max(abs(k_est - 1.0/R)) < 1e-3, 'Circle curvature error too large: %.4e', max(abs(k_est - 1.0/R)));

%% Test 2: C2 continuity across period boundary
[v0, d1_0, d2_0] = periodic_cubic_spline(s_k, R * cos(th), L, 0.0);
[vL, d1_L, d2_L] = periodic_cubic_spline(s_k, R * cos(th), L, L - 1e-12);
assert(abs(v0 - vL) < 1e-6 && abs(d1_0 - d1_L) < 1e-6 && abs(d2_0 - d2_L) < 1e-4, ...
    'Periodic spline C2 continuity broken across seam.');

%% Test 3: Built-in circuits, CSV import, & Driving Scenario Demo validate cleanly
sources = {'builtin_fsd', 'builtin_kidney', 'builtin_gp', 'sample_fsd_circuit.csv'};
if cfg.toolboxes.has_driving
    sources{end+1} = 'driving_scenario_demo';
end
for i = 1:numel(sources)
    tr = run_track_pipeline(sources{i}, cfg, false);
    assert(tr.N == cfg.track.n_points, 'Unexpected node count.');
    assert(tr.validation.width_valid, 'Track %s failed width check.', sources{i});
    assert(tr.validation.no_pinch, 'Track %s failed boundary pinch check.', sources{i});
    assert(tr.validation.seam_pos_gap < 0.05, 'Track %s seam pos gap too high.', sources{i});
end

results = struct('passed', true, 'num_sources_tested', numel(sources));
fprintf('[PASS] test_track_pipeline\n');
end
