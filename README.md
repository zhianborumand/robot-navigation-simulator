# Autonomous Differential-Drive Robot Simulator

**A MATLAB simulator of a two-wheeled robot with motor dynamics, wheel encoders, odometry, PI speed control and model predictive control (MPC), plus an interactive mission-control app.**

![PI vs MPC race on the slalom course](main/day7/results/app_race_slalom.png)

**Developers:** Zhian Borumand, Rubaiyat Mashrafi
**Software:** MATLAB R2022b, base MATLAB only (no toolboxes)
**Status:** Complete simulator. Results below come from `main/day6/runScenarios.m`.

---

## Headline results

Same robot, same course, same sensors. Only the controller changes.

| Square course | Lap time | RMS path error | Max path error |
|---|---|---|---|
| Open loop | 25.80 s | 35.3 mm | 108.0 mm |
| PI speed control | 26.50 s | 20.4 mm | 60.7 mm |
| **MPC** | **24.02 s** | **8.7 mm** | **46.9 mm** |

- **MPC cuts RMS path error by 57% compared with PI and finishes 9% faster on the square.** On all four courses it has the lowest path error: 14 vs 48 mm on the slalom, 11 vs 31 mm in the warehouse, 15 vs 21 mm on the figure 8.
- **A weaker motor barely affects the MPC.** With the right motor 15% weaker, PI's path error triples (20 → 65 mm), while MPC goes from 8.7 to 10.7 mm.
- **Better control doesn't fix bad sensing.** When the robot steers from its own wheel odometry, a right wheel worn by only 0.5 mm leaves it **about 1 m from the goal while it believes it has arrived**. This happens with PI and with MPC.

![controller comparison](main/day6/results/controller_comparison.png)
![PI vs MPC on four courses](main/day6/results/course_comparison.png)

---

## What the simulator models

Each time step (20 ms) runs the same chain as a real robot:

```
waypoints → controller → PWM duty → DC motors → true motion
                ↑                        ↓
          estimated pose ← odometry ← wheel encoders
```

| Block | Model | File |
|---|---|---|
| Kinematics | Differential drive, `v = (vR+vL)/2`, `ω = (vR−vL)/L`, L = 0.20 m | `day6/src/simulateRobot.m` |
| Motors | First-order lag per wheel, `dv/dt = (D·vmax − v)/τ`, τL = 0.3 s, τR = 0.8 s (deliberately mismatched) | `motorModel.m` |
| Encoders | 360 ticks/rev, 33 mm wheels, quantisation with leftover fractions carried forward, optional tick noise and wheel-radius error | `encoderModel.m` |
| Odometry | Dead reckoning from ticks; the true and estimated pose are kept separate so localisation error can be measured | `odometryUpdate.m` |
| Navigation | Proportional heading controller with waypoint switching | `navController.m` |
| Speed control | PI per wheel, with conditional-integration anti-windup | `piController.m` |
| **MPC** | Path-following MPC over pose **and** motor states (below) | `day6/src/mpcController.m` |

### The model predictive controller

The MPC replaces both the navigation controller and the two PI loops. It chooses the two PWM duties directly.

- **Prediction model:** 5 states `[x y θ vL vR]`, 2 inputs `[DL DR]`. The motor lags are part of the model, so the controller anticipates the slow right motor instead of reacting to it.
- **Horizon:** N = 15 steps of 0.1 s (1.5 s look-ahead).
- **Cost:** squared position error to reference points that march along the path, a small heading term, a heavier terminal weight, and penalties on duty size and duty change.
- **Constraints:** −1 ≤ duty ≤ 1 on every step.
- **Solver:** the nonlinear model is linearised along the previous optimal plan (linear time-varying MPC). The resulting box-constrained QP is solved with an accelerated projected-gradient method (FISTA), warm-started from the shifted plan. This needs no Optimization Toolbox, and a whole lap takes under a second to simulate.

The result barely depends on the tuning. Changing N (10 to 20), the position weight (20 to 80) or the smoothing weight (0.05 to 1.0) keeps the RMS path error on the square between 8 and 10 mm.

---

## Interactive app

```matlab
cd main/day7
RobotNavigatorApp
```

- **RUN** simulates and animates one controller. **RACE** runs PI and MPC on identical conditions side by side.
- The **orange ghost robot** shows where the robot *thinks* it is (odometry). **Pink dots** show the MPC's predicted path over its horizon.
- Course presets: square, slalom, warehouse, figure 8.
- Live settings: right motor τ and strength, encoder resolution, tick noise, wheel wear, MPC horizon, PI gains, encoder speed feedback, steering from odometry.
- Timeline scrubber, 0.5x to 8x playback, follow and overview camera, live telemetry HUD, PNG snapshots.

| Steering from odometry with a worn wheel | Follow camera with the MPC prediction |
|---|---|
| ![odometry drift](main/day7/results/app_odometry_drift.png) | ![follow camera](main/day7/results/app_follow_figure8.png) |

---

## Full scenario study

`main/day6/runScenarios.m` runs 19 scenarios, changing one thing at a time. It writes `main/day6/results/scenario_results.csv` and the figures above.

| Scenario | PI path RMS | MPC path RMS | PI time | MPC time |
|---|---|---|---|---|
| Square, true feedback | 20.4 mm | 8.7 mm | 26.50 s | 24.02 s |
| Slalom | 47.8 mm | 14.4 mm | 25.12 s | 19.68 s |
| Warehouse | 31.4 mm | 11.5 mm | 39.34 s | 33.30 s |
| Figure 8 | 21.2 mm | 15.1 mm | 30.92 s | 19.66 s |
| Right motor 15% weaker | 65.2 mm | 10.7 mm | 27.70 s | 25.58 s |
| Speed feedback from encoders | 23.4 mm | 8.8 mm | 26.56 s | 23.98 s |
| Steering from odometry (ideal 360-tick encoders) | 20.4 mm | 8.7 mm | 26.50 s | 24.02 s |
| + tick noise (σ = 0.5 tick/step) | 103.3 mm | 96.2 mm | 26.48 s | 24.02 s |
| + right wheel worn 0.5 mm | 226.0 mm | 210.2 mm | 26.32 s | 23.74 s |

![odometry navigation](main/day6/results/odometry_navigation.png)

**Reading the results honestly**
- The MPC is faster partly because it doesn't slow down for corners the way the proportional navigation law does (that law scales speed by `cos(heading error)`). It is both faster *and* closer to the path, but the speed gain isn't purely from "better control".
- "Goal error" is about 100 mm in every completed run because the run stops at the 0.10 m waypoint tolerance. Path error over the whole lap is the meaningful accuracy measure.
- Encoder quantisation alone costs under 1 mm of odometry error over a lap. Calibration error dominates.
- This is a simulation. The motor model is first order, the noise model is simple, and nothing has been validated on hardware yet.

---

## How to run

```matlab
cd main/day6
mpc_full_simulation        % one run, edit the settings at the top
runScenarios               % full study, saves results/*.png and the CSV
cd tests; runAllTests      % day 6 tests
cd ../../day7
RobotNavigatorApp          % interactive app
```

## Code structure

```
main/
  src/                     shared building blocks: motorModel, piController, navController,
                           encoderModel, odometryUpdate (each with a test in tests/)
  full_simulation.m        stage 2: waypoint navigation with motors and PI
  day1 … day5/             the original day-by-day experiments
  day6/                    encoders + odometry navigation, MPC, PI vs MPC study
    src/                   simulateRobot, mpcController, path functions, plotting
    tests/                 unit and regression tests, runAllTests.m
    results/               figures and scenario_results.csv
  day7/                    RobotNavigatorApp (interactive app) and screenshots
```

`day6/src/simulateRobot.m` is the only full simulation loop, built from the shared functions in `main/src`. The day 6 scripts and the day 7 app all call it, so they always run the same model. The tests include regressions against the Day 4 results (open loop 25.80 s), the near-perfect-encoder check (1e7 ticks/rev reproduces the true path to under 1 µm) and the MPC-beats-PI result.

## Development history

| Stage | Work |
|---|---|
| Day 1 | Kinematics, point navigation, heading-gain tuning |
| Day 2 | First-order motors, PWM, unequal motors |
| Day 3 | PI speed control. Drift in a 5 s straight-line test fell from 0.782 m to 0.083 m |
| Day 4 | Four-waypoint course with motors, PI on/off |
| Day 5 | Encoders integrated with the motor simulation, encoder speed feedback |
| Refactor | Functions in `src/` with unit tests, `full_simulation.m` |
| Day 6 | Odometry navigation, path-tracking metrics, MPC, PI vs MPC scenario study |
| Day 7 | Interactive app |

## Possible extensions

- **Sensor fusion:** an EKF that combines odometry with an IMU or occasional landmark fixes. The scenario study shows this is the main limit on real accuracy.
- **Learning-based MPC:** learn the gap between the MPC's model and the true robot (for example with a Gaussian process) and feed it back into the prediction.
- **Obstacles:** add them as state constraints in the MPC.
- **Hardware:** run the same controllers on a small robot with real encoders.

## Authors
- Rubaiyat Mashrafi (https://github.com/rubaiyatmashrafi)
- Zhian Borumand
