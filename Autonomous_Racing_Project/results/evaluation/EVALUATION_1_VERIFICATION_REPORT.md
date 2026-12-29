# Evaluation 1 Technical Audit & MATLAB R2026b Verification Report

**Project:** MathWorks Challenge Project 208 — *Obstacle-Aware Racing Line Generation with High-Fidelity Vehicle Dynamics Tracking*  
**Workspace:** `Autonomous_Racing_Project/`  
**Verification Environment:** MATLAB `26.2.0.3476561 (R2026b) Update 3` (`C:\Program Files\MATLAB\R2026b\bin\matlab.exe`)  
**Audit Date:** 16-Dec-2026  

---

## 1. Executive Verdict

Evaluation 1 (Modules 1–7) has been executed, audited, debugged, visually inspected, and **VERIFIED** end-to-end in MATLAB R2026b with Optimization Toolbox, Automated Driving Toolbox, Curve Fitting Toolbox, Robotics System Toolbox, Simulink, and Vehicle Dynamics Blockset installed and licensed. Both primary solvers (`quadprog`, `fmincon` SQP) and Base MATLAB fallbacks executed cleanly, all 6 automated unit/integration test suites passed (**6 / 6 PASS**), and the full end-to-end animated runner `run('run_eval1_demo.m')` passed **8 / 8** automated engineering validation checks.

Evaluation 2 (static obstacles, multi-track parameter sensitivity study, and Simulink/Vehicle Dynamics Blockset tracking) remains `NOT STARTED` per Evaluation 1 scope boundaries.

---

## 2. MATLAB Environment & License Audit

Recorded in [`matlab_environment_log.txt`](matlab_environment_log.txt):

| Product / Feature Key | Installed (`ver`) | License (`license('test', ...)`) | Verified Function (`which`) |
|---|---|---|---|
| MATLAB | 26.2 (`R2026b`) | Active | `ode45`, `spline`, `interp1` |
| Optimization Toolbox (`Optimization_Toolbox`) | 26.2 | `1` | `quadprog`, `fmincon` |
| Automated Driving Toolbox (`Automated_Driving_Toolbox`) | 26.2 | `1` | `drivingScenario` |
| Curve Fitting Toolbox (`Curve_Fitting_Toolbox`) | 26.2 | `1` | `csape` |
| Robotics System Toolbox (`Robotics_System_Toolbox`) | 26.2 | `1` | `bicycleKinematics` |
| Simulink (`Simulink`) | 26.2 | `1` | `sim` *(Eval 2 ready)* |
| Vehicle Dynamics Blockset (`Vehicle_Dynamics_Blockset`) | 26.2 | `1` | Installed *(Eval 2 ready)* |

---

## 3. Issues Found During MATLAB R2026b Execution & Fixes Applied

Genuine execution in MATLAB R2026b uncovered five bugs/engineering gaps that static inspection had not caught:

1. **Wrong Curve Fitting Toolbox license key in `config/check_toolboxes.m`**  
   - **Finding:** `safe_check('Curve_Toolbox', ...)` queried an invalid license feature name and returned `0` despite Curve Fitting Toolbox 26.2 being installed and licensed.  
   - **Fix:** Updated feature key to `'Curve_Fitting_Toolbox'`. Verified `has_curvefit = 1` cleanly.

2. **`driving_scenario_demo` opposite polygon winding & tight corner pinch in `track/load_track.m`**  
   - **Finding:** `roadBoundaries(sc)` on the closed-loop `drivingScenario` returned outer and inner boundary polygons (`rb{1}` `273.39 m`, `rb{2}` `229.41 m`) with opposite loop winding directions. Averaging raw index-matched boundaries collapsed the track length to `165.14 m` with `R_min = 0.21 m` and triggered a severe inner boundary pinch (`L = -15.926`).  
   - **Fix:** Added closed-polygon resampling (`resample_closed_poly`, `strip_dup_close`), start-index circular alignment, and automatic reversal check minimizing mean squared pairwise boundary distance in `extract_from_driving_scenario`, plus smooth circuit geometry in `build_demo_driving_scenario`.  
   - **Retest:** `'driving_scenario_demo'` processed cleanly (`L = 409.65 m`, `Min Half-Width = 3.75 m`, `R_min = 22.09 m`, `width_valid = 1`, `no_pinch = 1`, seam gap `2.38e-11 m`, zero warnings).

3. **Friction-circle overshoot on braking segments in `optimization/compute_velocity_profile.m`**  
   - **Finding:** Step 3 backward braking pass evaluated tire lateral usage `ry` at exit speed `v(ip1)` while Step 4 evaluated friction-circle ratio `fc_usage` at faster entry speed `v(i)`. This permitted `max(fc_usage) = 1.0538` on `MinTimeNLP` (failing `test_min_time_opt`'s `<= 1.03` assertion).  
   - **Fix:** Added a 4-step damped fixed-point refinement per backward braking step (`v_chk = max(v_est, v_next)` across `max(v_chk^2 * |kappa_i|, v_next^2 * |kappa_{i+1}|)`) and expanded wrap iterations to `8`.  
   - **Retest:** `max(fc_usage)` dropped to **`1.0105`** (Centerline), **`1.0042`** (MinCurvatureQP), and **`1.0110`** (`MinTimeNLP`), satisfying all friction-circle bounds (`<= 1.03`).

4. **Collocation spline ringing in `MinTimeNLP` & exitflag 2 (`config/default_config.m`, `optimization/solve_min_time_opt.m`)**  
   - **Finding:** With `cfg.opt.mintime_smooth_reg = 0.0` (and unused inside `mintime_obj`), `fmincon` SQP stopped with `exitflag = 2` (step tolerance) at `26.950 s` and exhibited minor curvature ringing near 67% lap progress.  
   - **Fix:** Activated periodic closed-loop 2nd-difference knot regularization (`d2c`) in `mintime_obj` and configured `cfg.opt.mintime_smooth_reg = 1.5e-3`.  
   - **Retest:** `fmincon` SQP converged cleanly with **`exitflag = 1`** in 59 iterations (`10.0 s`–`13.8 s`), achieving **`26.875 s`** (`-6.03%` vs. Centerline).

5. **Dynamic tracking wall infringement (`min_wall_margin = -0.0474 m`) in `optimization/simulate_trajectory_sync.m` and R2026b Dark Theme rendering**  
   - **Finding A (Tracking):** Original front-axle Stanley (`h_err_f = psi - psi_f`) combined with full bicycle feedforward `atan(L * k_f)` double-counted front-axle curvature advance `lf * k_f` (`~3.2 deg` at hairpins), cutting inward into tight corners (`max_cte = 0.631 m`, `min_wall_margin = -0.0474 m`, 14 wall-clipping steps). Replacing `cte_f` with pure CG `cte_cg` caused phase-lead loss and oscillation (`max_cte = 16.71 m`). Keeping front-axle projection `cte_f` for Stanley phase-lead damping while switching heading error to CG heading `h_err_cg` and setting `cfg.sim.stanley_gain = 4.2` eliminated the `lf * k_f` bias while preserving damping.  
   - **Retest A:** Completed closed lap cleanly with **`RMS CTE = 0.186 m`**, **`Max CTE = 0.580 m`**, **`RMS Heading Err = 1.73 deg`**, and strictly positive wall clearance (**`min_wall_margin = +0.052 m`**, zero boundary violations).  
   - **Finding B (Visual Rendering):** MATLAB R2026b defaulted figure axes to dark mode inside `'Color', 'w'` figures, obscuring black boundary lines and gray tick labels. Added `try theme(fig, 'light'); catch; end` across all plotting scripts, updated `caxis` -> `try clim(...); catch; caxis(...); end` in `animate_racing_line.m`, changed overlaid simulated trajectory color to high-contrast dashed black in `plot_eval1_summary.m`, and added the tracked curve entry to the g-g legend.  
   - **Coverage Enhancements Applied to Tests (without relaxing existing checks):** Tightened `run_eval1_checks` and `test_eval1_pipeline.m` to assert `sim_sync.min_wall_margin >= 0.0` plus output file verification; added `'driving_scenario_demo'` to `test_track_pipeline.m`; added `'GT'` preset + exact `kinematic_bicycle_rhs` state-derivative checks to `test_vehicle_models.m`.

---

## 4. Independent Module Verification Summary (`module_test_results.txt`)

| Module | Verified Scenarios / Solvers | Key Observed Outputs | Status |
|---|---|---|---|
| **1. Vehicle Models** | `FSD` & `GT` presets; `rk4_step`, `kinematic_bicycle_rhs`, `dynamic_bicycle_rhs`, `tire_lateral_force` (`linear` & `pacejka`) | FSD Step-Steer peak `r`: Kin `0.796`, Dyn-Lin `0.695`, Dyn-Pac `0.691` rad/s; Steady circle `R_kin = 18.08 m`, `R_pac = 18.57 m`, `ay = 4.179 m/s^2`; all finite | `VERIFIED` |
| **2. Track Processing** | `'builtin_fsd'`, `'builtin_kidney'`, `'builtin_gp'`, `'sample_fsd_circuit.csv'`, `'driving_scenario_demo'` | All 5 tracks: `N = 300`, `width_valid = 1`, `no_pinch = 1`; seam gap `<= 2.38e-11` (`driving_scenario`) to `1.54e-08 m` | `VERIFIED` |
| **3. Velocity Profile** | FSD circuit centerline (`compute_velocity_profile`) | Lap `28.601 s`, `v_min = 14.40 m/s`, `v_max = 36.00 m/s`, `max(vx - v_ceil) = 0.0`, `max_fc = 1.0105` | `VERIFIED` |
| **4. Min-Curvature QP** | `quadprog` (Optim Toolbox) & Base MATLAB PGD fallback | `quadprog`: `exitflag = 1`, `8` iters, `2.177 s` solve, `lap = 27.544 s`, `int_k2 = 0.3595`, `min_clr = 1.0501 m`. PGD fallback: `exitflag = 1`, `0.107 s`, `lap = 27.559 s`, `int_k2 = 0.3596` | `VERIFIED` |
| **5. Direct Min-Time NLP** | `fmincon` SQP & Base MATLAB spline search fallback | `fmincon`: `exitflag = 1`, `59` iters, `10.025 s` solve, `lap = 26.8748 s`, `int_k2 = 0.3832`, `min_clr = 1.0500 m`, `max_fc = 1.0110`. Fallback: `exitflag = 1`, `lap = 27.5585 s` | `VERIFIED` |
| **6. Tracking & Vis** | Closed-loop Pacejka tracking (`simulate_trajectory_sync`), `plot_eval1_summary`, `animate_racing_line` | `lap_completed = 1`, `actual_lap = 30.920 s` (`0.87 * v_ref`), `rms_cte = 0.1865 m`, `max_cte = 0.5796 m`, `rms_herr = 1.73 deg`, `min_wall_margin = +0.0524 m` | `VERIFIED` |

---

## 5. Automated Test Suite Results (`full_test_suite_log.txt`)

Command executed in MATLAB R2026b: `run('tests/run_all_tests.m')`

| Test Suite | Result | Duration / Scope Highlights |
|---|---|---|
| `test_vehicle_models` | `[PASS]` | RK4 4th-order convergence (`err_ratio > 12`), linear vs Pacejka saturation at 10 deg slip, FSD & GT maneuvers, kinematic RHS (`Xdot, Ydot, psidot, vdot`) |
| `test_track_pipeline` | `[PASS]` | Circle curvature (`err < 1e-3`), $C^2$ seam continuity, 5 track sources incl. CSV & `driving_scenario_demo` |
| `test_velocity_profile` | `[PASS]` | Cornering ceiling `v <= v_ceil`, speed bounds, `max(fc_usage) <= 1.03`, seam consistency, monotonic friction gain |
| `test_min_curvature_qp` | `[PASS]` | `int_k2` & lap-time reduction vs centerline, car+margin boundary clearance, Base MATLAB PGD fallback check |
| `test_min_time_opt` | `[PASS]` | Beats centerline & Min-Curvature QP lap time, boundary & friction circle (`<= 1.03`), Base MATLAB spline fallback |
| `test_eval1_pipeline` | `[PASS]` | End-to-end headless `run_eval1_demo('builtin_fsd', 'FSD', false)`: **8 / 8** checks, `min_wall_margin >= 0.0`, MAT/CSV/MD/PNG file verification |
| **Total** | **6 / 6 PASSED** | Total elapsed time: **`232.40 s`**, exit code `0` |

---

## 6. End-to-End Pipeline Benchmark (`eval1_demo_execution_log.txt` & `eval1_comparison_table.csv`)

Executed `run('run_eval1_demo.m')` (live animated mode enabled, `'FSD'` preset on `'builtin_fsd'` FSD Technical Circuit, $L = 739.68\text{ m}$, $N = 300$, $\text{effective half-width} = 1.050\text{ m}$):

| Trajectory | Lap Time [s] | Δ vs Centerline | Path Length [m] | Curvature Energy $\int \kappa^2 ds$ | Mean Speed [m/s] | Max Speed [m/s] | Min Clearance [m] | Max FC Ratio |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| **Centerline** | `28.601` | — | `739.68` | `0.3959` | `27.52` | `36.00` | `2.999` | `1.010` |
| **MinCurvatureQP** | `27.544` | `-1.057 s (-3.69%)` | `755.01` | `0.3595` | `29.09` | `36.00` | `1.050` | `1.004` |
| **MinTimeNLP** | `26.875` | `-1.726 s (-6.03%)` | `717.71` | `0.3832` | `28.31` | `36.00` | `1.050` | `1.011` |

*Engineering Check:* Min-Time NLP beats Min-Curvature QP by `0.669 s` (`2.43%`) by cutting apex distance (`717.71 m` vs. `755.01 m`) while maintaining `>= 1.050 m` clearance (`0.70 m` half-width + `0.35 m` safety buffer) and staying below the `1.03` friction-circle limit (`max_fc = 1.011`).

**Automated Validation Checks (`run_eval1_demo.m`):** **8 / 8 PASS** (`Overall Validation Status: PASS`).

---

## 7. Inspected Figures & Saved Evidence Files

All figures rendered cleanly in Light Theme and were inspected visually:
- [`../figures/vehicle_validation.png`](../figures/vehicle_validation.png) — Step-steer yaw rate & slip angles, steady circle (`R_kin = 18.1 m` vs. `R_pac = 18.6 m`), slalom comparison.
- [`../figures/track_validation.png`](../figures/track_validation.png) — `builtin_fsd` centerline, left/right walls, Start/Finish marker, $\kappa(s)$, heading & half-width bounds.
- [`../figures/velocity_profile_centerline.png`](../figures/velocity_profile_centerline.png) — Centerline speed vs cornering ceiling, longitudinal/lateral acceleration, and friction-circle ratio bounded near `1.0`.
- [`../figures/eval1_trajectories_comparison.png`](../figures/eval1_trajectories_comparison.png) — Track overlay of all 3 trajectories plus speed-colored Min-Time path with tracked dynamic vehicle trace tightly aligned.
- [`../figures/eval1_speed_curvature_profiles.png`](../figures/eval1_speed_curvature_profiles.png) — Synchronized speed, curvature, and acceleration vs. normalized lap progress (`%`).
- [`../figures/eval1_laptime_and_gg.png`](../figures/eval1_laptime_and_gg.png) — Quantitative lap-time bars and g-g diagram including static $\mu g$ circle, optimized points (with aero downforce expansion), and Pacejka tracked points.
- [`../figures/eval1_2d_animation_snapshot.png`](../figures/eval1_2d_animation_snapshot.png) — Closed-loop animated playback snapshot with oriented chassis, steered front wheels, heading/steering vectors, telemetry HUD, live g-g circle, and speed comparison trace.

Evidence & structured result files saved:
- `results/data/eval1_results.mat`
- `results/evaluation/eval1_comparison_table.csv`
- `results/evaluation/eval1_summary.md`
- `results/evaluation/matlab_environment_log.txt`
- `results/evaluation/module_test_results.txt`
- `results/evaluation/full_test_suite_log.txt`
- `results/evaluation/eval1_demo_execution_log.txt`
- `results/evaluation/EVALUATION_1_VERIFICATION_REPORT.md`
