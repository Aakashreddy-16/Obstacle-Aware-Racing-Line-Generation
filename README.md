# Obstacle-Aware-Racing-Line-Generation
Obstacle-Aware Racing Line Generation with High-Fidelity Vehicle Dynamics Tracking
# Obstacle-Aware Racing Line Generation with High-Fidelity Vehicle Dynamics Tracking

**MathWorks Challenge Project 208: Path Planning for Autonomous Race Cars**  
**Target Environment:** MATLAB Online / Simulink Online (pure `.m` scripts, zero local installation required)

---

## Current Status: Evaluation 1 Complete (`IMPLEMENTED`) — Ready for MATLAB Online Testing

All **Evaluation 1 (Weeks 1–8)** modules, synchronized closed-loop dynamic bicycle playback, interactive 2D visualization, and automated test suites are implemented inside `Autonomous_Racing_Project/`.  
See [IMPLEMENTATION_PROGRESS.md](IMPLEMENTATION_PROGRESS.md) for module-by-module status, algorithms, and verification notes.

---

## Quick Start in MATLAB Online

1. Open MATLAB Online and set the working directory to `Autonomous_Racing_Project/`:
   ```matlab
   cd Autonomous_Racing_Project
   ```
2. Run the entire **Evaluation 1** pipeline end-to-end (initializes paths, checks toolboxes, validates vehicle models, processes track splines, solves Minimum-Curvature QP & Minimum-Time NLP, compares lap times, simulates synchronized dynamic bicycle tracking, saves figures/data, and launches live 2D animation):
   ```matlab
   run_eval1_demo
   ```
3. Optional arguments for `run_eval1_demo(track_source, preset, animate_flag)`:
   ```matlab
   % Built-in tracks: 'builtin_fsd' (default), 'builtin_kidney', 'builtin_gp', or 'sample_fsd_circuit.csv'
   % Vehicle presets: 'FSD' (default Formula Student Driverless) or 'GT' (GT Race Car)
   out = run_eval1_demo('builtin_kidney', 'FSD', true);
   out = run_eval1_demo('builtin_gp', 'GT', true);
   out = run_eval1_demo('sample_fsd_circuit.csv', 'FSD', true);
   ```
4. Run the full automated unit & integration test suite:
   ```matlab
   addpath('config');
   setup_project_paths();
   run_all_tests
   ```

---

## Directory Structure

```text
Autonomous_Racing_Project/
├── config/
│   ├── setup_project_paths.m         % Path setup & results directory initialization
│   ├── check_toolboxes.m             % Safe toolbox license/install detection & fallback log
│   └── default_config.m              % Unified SI parameters ('FSD' & 'GT' presets)
├── vehicle/
│   ├── rk4_step.m                    % Fixed-step 4th-order Runge-Kutta integrator
│   ├── tire_lateral_force.m          % Linear & Pacejka Magic Formula lateral tire models
│   ├── kinematic_bicycle_rhs.m       % Kinematic bicycle ODE
│   ├── dynamic_bicycle_rhs.m         % 6-state planar dynamic bicycle ODE w/ aero & load transfer
│   ├── simulate_bicycle.m            % Unified bicycle simulator returning standardized sim_state
│   └── run_vehicle_models.m          % Step-steer, steady-state circle, & slalom validation
├── track/
│   ├── periodic_cubic_spline.m       % Base-MATLAB C2 periodic cubic spline solver
│   ├── load_track.m                  % Built-in circuits, TUMFTM CSV, & drivingScenario importer
│   ├── process_track.m               % Arc-length resampling, heading, curvature, pinch checks
│   ├── run_track_pipeline.m          % Module 2 runner & boundary validation plots
│   └── data/sample_fsd_circuit.csv   % Sample 4-column TUMFTM-format CSV circuit
├── optimization/
│   ├── evaluate_path_geometry.m      % Periodic spline arc-length, heading, & curvature
│   ├── compute_velocity_profile.m    % Cornering ceiling + closed-loop fwd/bwd friction-circle passes
│   ├── run_velocity_profile.m        % Module 3 runner & acceleration/friction plots
│   ├── build_trajectory_struct.m     % Standardized trajectory struct builder
│   ├── solve_min_curvature_qp.m      % Iterative linearized QP via quadprog (w/ PGD fallback)
│   ├── solve_min_time_opt.m          % Direct Minimum-Time NLP via fmincon (w/ spline search fallback)
│   ├── run_raceline_comparison.m     % Benchmark: Centerline vs. Min-Curvature vs. Min-Time
│   └── simulate_trajectory_sync.m    % Closed-loop Dynamic Bicycle Stanley tracker for 2D playback
├── results/
│   ├── animate_racing_line.m         % Real-time 2D animation w/ footprint, steered tires & g-g HUD
│   ├── plot_eval1_summary.m          % Comparison figures (trajectories, v/kappa, lap times, g-g)
│   ├── animations/                   % Animation outputs
│   ├── figures/                      % Saved PNG figures
│   ├── data/                         % Saved MAT workspaces (eval1_results.mat)
│   └── evaluation/                   % CSV benchmark tables & Markdown evaluation summaries
├── tests/
│   ├── test_vehicle_models.m         % RK4 order, tire saturation, & maneuver checks
│   ├── test_track_pipeline.m         % Circle curvature, C2 seam continuity, CSV & built-in tracks
│   ├── test_velocity_profile.m       % Friction-circle limits, seam continuity, mu monotonicity
│   ├── test_min_curvature_qp.m       % Curvature reduction, boundary clearance, & fallback checks
│   ├── test_min_time_opt.m           % Lap-time reduction, bounds, friction-circle, & fallback checks
│   ├── test_eval1_pipeline.m         % Full end-to-end headless Eval 1 integration check
│   └── run_all_tests.m               % Master test runner
├── run_eval1_demo.m                  % Single-command Evaluation 1 end-to-end pipeline
├── IMPLEMENTATION_PROGRESS.md        % Detailed module progress, test status, & results log
└── README.md
```

---

## Toolbox Requirements & Fallback Behavior

| Module | Primary Toolbox | Automatic Fallback | What Is Lost in Fallback |
|---|---|---|---|
| **Vehicle Models** (`/vehicle`) | Base MATLAB | Pure Base MATLAB ODE/RK4 | None (adds nonlinear Pacejka tires & load transfer). |
| **Track Processing** (`/track`) | Automated Driving Toolbox (`drivingScenario`), Curve Fitting Toolbox | Base MATLAB C2 periodic cubic spline + built-in/CSV tracks | Interactive Driving Scenario Designer authoring (spline math & $C^2$ accuracy remain identical). |
| **Velocity Profile & 2D Vis** | Base MATLAB | None needed | None. |
| **Min-Curvature QP & Min-Time NLP** (`/optimization`) | **Optimization Toolbox** (`quadprog`, `fmincon`) | Base MATLAB Spectral Projected Gradient QP + periodic knot lap-time search | Solver speed (seconds vs. ~50–500 ms) and formal interior-point/SQP optimality tolerances. |
| **Simulink Tracking** *(Eval 2, Weeks 9–16)* | Simulink + Vehicle Dynamics Blockset | Dynamic Bicycle Simulink fallback | 4-wheel weight transfer & VDB chassis blocks. |

---

## Evaluation 2 Roadmap (Upcoming — Weeks 9–16)
- Static obstacle modeling in Frenet $(s, n)$ frame with left/right passing corridor replanning.
- Automated 3+ track benchmark & parameter sensitivity sweeps ($\mu$, vehicle mass $m$, track width $W$).
- Programmatic `.slx` builder targeting **Vehicle Dynamics Blockset** (with Dynamic Bicycle Simulink fallback), Stanley / Pure Pursuit steering, PI speed control, and cross-track/heading error metrics.
