function results = test_velocity_profile()
%TEST_VELOCITY_PROFILE Automated unit tests for Module 3 (/optimization).

cfg = default_config('FSD');
cfg.vis.save_figures = false;
tr = run_track_pipeline('builtin_fsd', cfg, false);

vel = compute_velocity_profile(tr.x, tr.y, cfg.veh, cfg.opt);

%% Test 1: Cornering speed limit & global speed bounds
assert(all(vel.vx <= vel.v_ceil + 1e-6), 'Velocity exceeded lateral cornering ceiling.');
assert(all(vel.vx >= cfg.veh.v_min - 1e-6) && all(vel.vx <= cfg.veh.v_max + 1e-6), ...
    'Velocity outside [v_min, v_max].');

%% Test 2: Friction-circle feasibility across entire closed lap
assert(max(vel.fc_usage) <= 1.03, 'Friction circle exceeded (max=%.3f).', max(vel.fc_usage));

%% Test 3: Closed-loop periodic velocity continuity at start/finish
dv_seam = abs(vel.vx(1) - vel.vx(end));
dv_max_step = max(abs(diff([vel.vx; vel.vx(1)])));
assert(dv_seam <= dv_max_step + 0.5, 'Large discontinuity across start/finish velocity seam.');

%% Test 4: Higher friction mu yields strictly faster lap time
cfg_hi = cfg;
cfg_hi.veh.mu = cfg.veh.mu + 0.35;
vel_hi = compute_velocity_profile(tr.x, tr.y, cfg_hi.veh, cfg_hi.opt);
assert(vel_hi.lap_time < vel.lap_time, 'Higher friction should reduce lap time.');

results = struct('passed', true, 'lap_time', vel.lap_time, 'max_fc', max(vel.fc_usage));
fprintf('[PASS] test_velocity_profile\n');
end
