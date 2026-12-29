function results = test_vehicle_models()
%TEST_VEHICLE_MODELS Automated unit tests for Module 1 (/vehicle).

cfg = default_config('FSD');
veh = cfg.veh;

%% Test 1: RK4 4th-order convergence on exponential decay dy/dt = -y
y_exact = exp(-1.0);
y_coarse = 1.0;
for k = 1:10
    y_coarse = rk4_step(@(y) -y, y_coarse, 0.1);
end
y_fine = 1.0;
for k = 1:20
    y_fine = rk4_step(@(y) -y, y_fine, 0.05);
end
err_ratio = abs(y_coarse - y_exact) / max(abs(y_fine - y_exact), 1e-16);
assert(err_ratio > 12.0, 'RK4 convergence order check failed (ratio=%.2f).', err_ratio);

%% Test 2: Tire lateral force sign & Pacejka saturation below linear
[Fyf_lin, ~, af_lin, ~] = tire_lateral_force(15.0, 0.0, 0.0, deg2rad(10), 1200, 1300, veh, 'linear');
[Fyf_pac, ~, af_pac, ~] = tire_lateral_force(15.0, 0.0, 0.0, deg2rad(10), 1200, 1300, veh, 'pacejka');
assert(abs(af_lin - deg2rad(10)) < 1e-9 && abs(af_pac - deg2rad(10)) < 1e-9, 'Slip angle mismatch.');
assert(Fyf_lin > 0 && Fyf_pac > 0, 'Positive steering should produce positive lateral force.');
assert(Fyf_pac < Fyf_lin, 'Pacejka tire must saturate below linear stiffness at 10 deg slip.');

%% Test 3: Validation maneuvers run cleanly & produce physical steady-state behavior
cfg.vis.save_figures = false;
veh_rep = run_vehicle_models(cfg, false);
assert(veh_rep.steady_circle.R_kin > 10.0 && veh_rep.steady_circle.R_kin < 40.0, ...
    'Steady-state kinematic radius out of expected range.');
assert(veh_rep.steady_circle.R_pac > veh_rep.steady_circle.R_kin * 0.9, ...
    'Dynamic radius should remain physical.');
assert(all(isfinite(veh_rep.slalom.dyn_pac.X)) && all(isfinite(veh_rep.step_steer.dyn_pac.r)), ...
    'Non-finite values encountered in bicycle simulations.');

%% Test 4: GT race car preset & kinematic RHS forward state sanity
cfg_gt = default_config('GT');
delta_t = deg2rad(3.0);
dx_kin = kinematic_bicycle_rhs([0; 0; 0; 20.0], [delta_t; 1.0], cfg_gt.veh);
beta_exp = atan((cfg_gt.veh.lr / cfg_gt.veh.L) * tan(delta_t));
assert(all(isfinite(dx_kin)) && abs(dx_kin(1) - 20.0 * cos(beta_exp)) < 1e-9 && ...
    abs(dx_kin(2) - 20.0 * sin(beta_exp)) < 1e-9 && dx_kin(3) > 0 && abs(dx_kin(4) - 1.0) < 1e-9, ...
    'Kinematic bicycle RHS failed sanity check.');
veh_rep_gt = run_vehicle_models(cfg_gt, false);
assert(veh_rep_gt.steady_circle.ay_pac > 2.0 && all(isfinite(veh_rep_gt.step_steer.dyn_pac.ay)), ...
    'GT preset dynamic validation failed.');

results = struct('passed', true, 'R_kin', veh_rep.steady_circle.R_kin, 'R_pac', veh_rep.steady_circle.R_pac);
fprintf('[PASS] test_vehicle_models\n');
end
