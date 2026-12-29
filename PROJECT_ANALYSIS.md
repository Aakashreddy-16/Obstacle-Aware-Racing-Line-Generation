# Project Analysis: MathWorks Challenge Project 208 — Path Planning for Autonomous Race Cars

**Proposed Project Title:** *Obstacle-Aware Racing Line Generation with High-Fidelity Vehicle Dynamics Tracking*  
**Challenge Reference:** [MathWorks Challenge Project Hub — Project 208](https://github.com/mathworks/MATLAB-Simulink-Challenge-Project-Hub/blob/main/projects/Path%20Planning%20for%20Autonomous%20Race%20Cars/README.md)  
**Target Environment:** MATLAB Online / MathWorks Campus or Trial License (`.m` scripts and `.slx` Simulink models)

---

## 1. Problem Statement, Suggested Steps, and Advanced Goals

### 1.1 Problem Statement
MathWorks Challenge Project 208 (*Path Planning for Autonomous Race Cars*, Bachelor's/Master's level) challenges participants to develop an optimization-based algorithm in MATLAB (using **Optimization Toolbox**) to compute an optimal racing line for autonomous race cars (such as Formula Student Driverless or Indy Autonomous Challenge vehicles). Because the fastest path around a circuit balances shorter distance against gentler cornering radii that permit higher speeds, finding the racing line is naturally posed as a constrained trajectory optimization problem.

### 1.2 Suggested Steps (Core MVP)
The Challenge Project README outlines seven core steps:
1. Research optimization-based path planning methods for racing.
2. Define a basic bicycle vehicle model of the car (referencing `bicycleKinematics`).
3. Create or import a racetrack using **RoadRunner** or **Driving Scenario Designer**.
4. Generate a minimum-time velocity profile along a known racetrack.
5. Formulate and solve a trajectory optimization problem (either **minimizing lap time** or **minimizing curvature**) using **Optimization Toolbox**.
6. Build a 2D real-time visualization of the vehicle trajectory.
7. Validate robustness of the algorithm across different racetracks.

### 1.3 Advanced Project Goals
The Challenge Project README specifies two advanced extensions:
1. **Static Obstacles & High-Fidelity Vehicle Dynamics Tracking:** Place static obstacles on the track, recompute the optimal collision-free racing line, and feed the resulting racing line and velocity profile into a high-fidelity **Vehicle Dynamics Blockset** Simulink model controlled by autonomous path-tracking techniques.
2. **Electro-Mechanical Co-Simulation (Optional Stretch):** Incorporate electrical and 3D mechanical behavior via **Simscape Vehicle Templates** to tune suspension and account for battery usage in the optimization. *(Note: Our 16-week scope targets Advanced Track 1, with a dynamic bicycle model fallback in Simulink if Vehicle Dynamics Blockset is unavailable.)*

---

## 2. Review of Reference Repository and Existing Accepted Submissions

### 2.1 Background Reference: `janismac/RacingTrajectoryOptimization`
- **Author & Repository:** Janis Macwan — [janismac/RacingTrajectoryOptimization](https://github.com/janismac/RacingTrajectoryOptimization) (RWTH Aachen Bachelor's Thesis)
- **Method:** Real-time receding-horizon MPC/QP trajectory optimization (~50 ms per solve with IBM ILOG CPLEX; falls back to MATLAB `quadprog` with sparse matrices). Models the car as a 4-state discrete point-mass double integrator (`[px; py; vx; vy]`, acceleration inputs `[ax; ay]`) over a 50-step horizon (`dt = 0.1 s`). Implements two variants:
  - `SCR` (`SCR_optimizer.m`, `SCR_QP.m`): Restricts positions inside convex track polygons with a circular 16-tangent acceleration limit (`a_max = 22 m/s^2`).
  - `SL` (`SL_optimizer.m`, `SL_QP.m`): Linearizes track boundaries around the closest reference checkpoint with a trust region (`±3 m`) and a speed-dependent asymmetric acceleration ellipse (`SL_acceleration_constraint_tangent.m`).
- **Limitations:** As noted in `main.m`, the simulation assumes the vehicle executes the point-mass acceleration commands perfectly (`x0 = Ad*x0 + Bd*u`). There is no bicycle dynamics model, no steering/speed tracking controller, no Simulink integration, no static obstacles, and only a single test track (`testTrack1.m`).

### 2.2 Submission 1: Gautam Shetty (`putta54/MW208_Raceline_Optimization`)
- **Affiliation & Date:** Indian Institute of Technology Roorkee (Submitted 2022-01-02) — [Repository](https://github.com/putta54/MW208_Raceline_Optimization)
- **Approach:**
  - **Track Data:** Reads `[x, y, twr, twl]` CSV files from `TUMFTM/racetrack-database` (e.g., `Silverstone.csv`), resampled to 1,500 points (`minCurvaturePathGenFunction.m`, `shortestPathGenFunction.m`).
  - **Path Optimization:** Implements a global `quadprog` formulation following Braghin et al. (2008, *Race Driver Model*) and Heilmeier et al. (2019), using lateral interpolation weight $\alpha \in [0, 1]$ between inner and outer boundaries with a closed-loop constraint $\alpha_1 = \alpha_n$. Also generates a shortest-path QP baseline. Omits the $2x'y'$ cross-term (single-shot QP without iterative reference-line relinearization).
  - **Velocity Profiling:** Implements `velProfCalcFunction.m` following Friedl (2017) and Velenis & Tsiotras (2005), locating curvature peaks via `findpeaks` (using File Exchange `curvature.m`/`circumcenter.m`), computing critical cornering speeds, and running forward acceleration and backward braking passes with combined friction-circle limits and aerodynamic drag ($-v^2$ term), reporting 96.6 s for Silverstone and 109 s for Spa under F1 parameters.
  - **Tracking:** Adds a 3-DOF Simulink model (`contollerModel.slx`, `setUpForControllerModel.m`) using a Stanley steering controller.
- **Observed Limitations:**
  - No static obstacle avoidance.
  - Uses a simplified 3-DOF Simulink model rather than **Vehicle Dynamics Blockset**, and requires manual `findchangepts` tuning to handle $\pm 180^\circ$ heading wrapping in `setUpForControllerModel.m`.
  - No minimum-time trajectory formulation (only minimum-curvature and shortest-path QPs).
  - No systematic multi-track parameter sensitivity study.

### 2.3 Submission 2: Arthur Rodriguez (`Arttrm/MW_EiI_208_Trajectory_Planning_and_Tracking`)
- **Affiliation & Date:** University of Southampton (Submitted 2021-09-02) — [Repository](https://github.com/Arttrm/MW_EiI_208_Trajectory_Planning_and_Tracking)
- **Approach:**
  - **Vehicle Model & Control:** Builds a custom nonlinear 4-wheel 1/10th-scale RC car model (`mCar = 1.32 kg`, `lWheelbase = 0.26 m`) with a Dugoff tire model in Simulink (`Model_Init_Script.m`, `Simulink_Model_v13.slx`). Uses Pure Pursuit for steering and classical feedback control for speed against a friction-circle target.
  - **Trajectory Optimization:** `Trajectory_Optimizer.m` uses `quadprog` to minimize a weighted combination $H = r H_S + (1 - r) H_C$ of shortest-path ($H_S$) and approximate minimum-curvature ($H_C$) objectives with $\alpha \in [0.05, 0.95]$ (fixing $\alpha_1 = 0.5$ and concatenating 5 track laps instead of periodic closure). Also extends the planner inside Simulink (`coder.extrinsic('quadprog')`) for online receding-horizon obstacle avoidance (demonstrated with 2 static + 1 moving obstacle in README GIFs).
  - **Evaluation:** `Performance_Calculator.m` computes mean and peak orthogonal cross-track error alongside lap time across centerline, shortest, minimum-curvature, offline compromise, and online trajectories.
- **Observed Limitations:**
  - Models a custom 1/10th-scale RC car rather than a full-scale race car in **Vehicle Dynamics Blockset**.
  - Uses a heuristic convex blend (`rTrajOpt`) of shortest-path and minimum-curvature QPs rather than solving a true **minimum-time** optimization problem subject to vehicle dynamics limits.
  - Evaluates only custom synthetic RC track geometries (`Track_Data.m`) without multi-circuit robustness testing or systematic parameter sensitivity sweeps ($\mu$, mass, track width).

### 2.4 Submission 3: Jakeb Chouinard (`borealis31/MW208_AUTON_RACECARS`)
- **Affiliation & Date:** University of Waterloo (Submitted 2021-08-09) — [Repository](https://github.com/borealis31/MW208_AUTON_RACECARS)
- **Approach:**
  - **Track Creation/Import:** Uses Automated Driving Toolbox (`drivingScenario`) for `kidneyBeanTest.m`, `oblongTest.m`, and `silverstoneTest.m` (imported from OpenStreetMap `silverstone.osm`).
  - **Path Optimization:** `discreteWaypointOptimizer.m` iterates through waypoints along local track-normal chords, optimizing each point individually with `patternsearch` (Global Optimization Toolbox) to minimize weighted local tangent-difference norms ($0.5 K_{n-1} + K_0 + 0.5 K_{n+1}$), using **Curve Fitting Toolbox** (`fnder`, `ppval`) for spline derivatives.
  - **Velocity Profiling & Visualization:** `velocityProfiler.m` implements Tyler Friedl's (2017) point-mass friction-ellipse velocity profiler around `islocalmin(vCrit)` corner apexes and animates the 2D point-mass trajectory.
- **Observed Limitations:**
  - Derivative-free per-waypoint `patternsearch` is slow and lacks the convexity/speed advantages of global QP or structured NLP.
  - **No** kinematic or dynamic bicycle model, **no** tracking controller, and **no** Simulink or Vehicle Dynamics Blockset simulation.
  - **No** static obstacle handling, **no** minimum-time vs. minimum-curvature comparison, and **no** parameter sensitivity analysis.

---

## 3. Summary Comparison & Research Gaps Targeted by Our Project

| Capability | Shetty (`putta54`) | Rodriguez (`Arttrm`) | Chouinard (`borealis31`) | Macwan (`janismac`) | **Our Project Scope** |
|---|---|---|---|---|---|
| Track Import / Geometry & Splines | TUMFTM CSV | Custom RC tracks | `drivingScenario` + OSM | Polygon test track | Multi-source (DSD / coordinate CSV + parametric circuits) with periodic spline curvature |
| Minimum-Curvature QP (`quadprog`) | Yes (single-shot) | Yes (blended w/ shortest) | No (`patternsearch`) | No (MPC progress) | **Yes (iterative / exact QP with periodic closure)** |
| Minimum-Time Formulation | Velocity profile only | Heuristic blend (`rTrajOpt`) | Velocity profile only | Receding-horizon progress | **Yes (direct minimum-time optimization compared head-to-head with min-curvature)** |
| Velocity Profile (Friction Limits) | Yes (fwd/bwd + drag) | Speed target from friction circle | Yes (Friedl point-mass) | Implicit in MPC | **Yes (cornering limit + fwd/bwd longitudinal-lateral coupling)** |
| Static Obstacle Avoidance | **No** | Yes (online RC track) | **No** | **No** | **Yes (obstacle-aware corridor bounds + safety buffer + recomputed optimal line)** |
| Vehicle Model in MATLAB | Point-mass | Custom 1/10 RC (Simulink) | Point-mass only | Double integrator | **Kinematic & Dynamic Bicycle Models (MATLAB)** |
| High-Fidelity Simulink Tracking | 3-DOF + Stanley | Custom 4-wheel RC + Pure Pursuit | **No** | **No** | **Vehicle Dynamics Blockset + Stanley/Pure Pursuit + PI speed (w/ dynamic bicycle Simulink fallback)** |
| Multi-Track + Sensitivity Study | Partial (2 tracks) | **No** | Partial (3 tracks, no sweep) | **No** | **3+ diverse tracks + sensitivity study ($\mu$, mass, track width)** |

### Key Gaps Addressed
1. **Obstacle-Aware Global & Local Replanning:** Computing optimal collision-free racing lines around static track obstacles using obstacle-adjusted lateral corridor constraints and safety margins, verified across both minimum-curvature and minimum-time planners.
2. **Minimum-Curvature vs. Minimum-Time Head-to-Head Comparison:** Explicitly quantifying when and why a true minimum-time formulation (trading shorter path length vs. cornering radius under acceleration/braking limits) outperforms pure minimum-curvature QP, rather than relying on an ad-hoc geometric weight.
3. **High-Fidelity Vehicle Dynamics Blockset Tracking:** Closing the loop between optimized reference trajectories and a full-scale race vehicle in Simulink + Vehicle Dynamics Blockset (with a clean Simulink dynamic bicycle fallback), reporting quantitative lap time, RMS/peak cross-track error, and heading error.
4. **Cross-Track Robustness & Parameter Sensitivity:** Systematic benchmarking across at least 3 distinct track layouts and sweeping tire-road friction ($\mu$), vehicle mass ($m$), and track width ($W$) to understand physical sensitivity and controller robustness.

---

## 4. References Cited
1. MathWorks Challenge Project 208: *Path Planning for Autonomous Race Cars* — [README.md](https://github.com/mathworks/MATLAB-Simulink-Challenge-Project-Hub/blob/main/projects/Path%20Planning%20for%20Autonomous%20Race%20Cars/README.md) and [submissions.md](https://github.com/mathworks/MATLAB-Simulink-Challenge-Project-Hub/blob/main/projects/Path%20Planning%20for%20Autonomous%20Race%20Cars/submissions.md).
2. Janis Macwan, *Real-time Trajectory Optimization for Autonomous Vehicle Racing* — [janismac/RacingTrajectoryOptimization](https://github.com/janismac/RacingTrajectoryOptimization).
3. Gautam Shetty, *Optimal Raceline Generation and Tracking for Autonomous Race Cars* — [putta54/MW208_Raceline_Optimization](https://github.com/putta54/MW208_Raceline_Optimization).
4. Arthur Rodriguez, *RC Race Car Trajectory Optimization and Tracking Control* — [Arttrm/MW_EiI_208_Trajectory_Planning_and_Tracking](https://github.com/Arttrm/MW_EiI_208_Trajectory_Planning_and_Tracking).
5. Jakeb Chouinard, *Curvature-Based Path and Velocity Optimization for Autonomous Racecars* — [borealis31/MW208_AUTON_RACECARS](https://github.com/borealis31/MW208_AUTON_RACECARS).
6. Literature cited within the reference submissions: Braghin et al. (2008), *Race Driver Model* (`Computers & Structures`); Heilmeier et al. (2019), *Minimum curvature trajectory planning and control for an autonomous race car* (`Vehicle System Dynamics`); Friedl (2017), *Optimized Trajectory Generation for Car-Like Robots on a Closed-Loop Track*; Velenis & Tsiotras (2005), *Optimal velocity profile generation for given acceleration limits*.
