# Autonomous Differential-Drive Robot Simulator

One layer at a time, a two-wheeled robot was constructed in MATLAB. Kinematics comes first, followed by lagging motors, PI speed loops, and wheel encoders that count ticks and make little mistakes. Finally, a model predictive controller was introduced, which simultaneously replaced the navigation law and the PI loops. You may see everything happen with the app at the end.

![PI vs MPC race on the slalom course](main/day7/results/app_race_slalom.png)

**Zhian Borumand and Rubaiyat Mashrafi.** MATLAB R2022b, base MATLAB only, no toolboxes. Every number below comes from `main/day6/runScenarios.m`.

---

## What we found

Same robot, same course, same sensors. Only the controller changes.

| Square course | Lap time | RMS path error | Max path error |
|---|---|---|---|
| Open loop | 25.80 s | 35.3 mm | 108.0 mm |
| PI speed control | 26.50 s | 20.4 mm | 60.7 mm |
| **MPC** | **24.02 s** | **8.7 mm** | **46.9 mm** |

On the square, the MPC keeps about 57% closer to the path than PI (8.7 mm RMS against 20.4 mm) and finishes 2.5 s sooner. It beat PI on every course we tried: 14 mm against 48 on the slalom, 11 against 31 in the warehouse, 15 against 21 on the figure 8.

Make the right motor 15% weaker and PI gets three times worse, from 20 mm of path error to 65. The MPC barely notices (10.7 mm). The motor lag is inside its prediction model, so it plans around a slow wheel instead of chasing it.

The result that bothered us most has nothing to do with control. Let the robot steer from its own wheel odometry, wear the right wheel down by half a millimetre, and it parks itself about a metre from the goal, sure it has arrived. PI and MPC fail in exactly the same way. A smarter controller can't fix a sensor that's quietly lying to it.

![controller comparison](main/day6/results/controller_comparison.png)
![PI vs MPC on four courses](main/day6/results/course_comparison.png)

---

## What's in the model

Every 20 ms step runs the same chain a real robot would:

```
waypoints → controller → PWM duty → DC motors → true motion
                ↑                        ↓
          estimated pose ← odometry ← wheel encoders
```

| Block | Model | File |
|---|---|---|
| Kinematics | Differential drive, `v = (vR+vL)/2`, `ω = (vR−vL)/L`, L = 0.20 m | `day6/src/simulateRobot.m` |
| Motors | First-order lag per wheel, `dv/dt = (D·vmax − v)/τ`, τL = 0.3 s, τR = 0.8 s (mismatched on purpose) | `motorModel.m` |
| Encoders | 360 ticks/rev, 33 mm wheels, quantisation with leftover fractions carried forward, optional tick noise and wheel-radius error | `encoderModel.m` |
| Odometry | Dead reckoning from ticks. True and estimated pose are kept apart so the error can be measured | `odometryUpdate.m` |
| Navigation | Proportional heading controller with waypoint switching | `navController.m` |
| Speed control | PI per wheel, conditional-integration anti-windup | `piController.m` |
| **MPC** | Path-following MPC over pose and motor states (below) | `day6/src/mpcController.m` |

### The MPC

It replaces `navController` and both PI loops, and picks the two PWM duties directly. The prediction model carries five states, `[x y θ vL vR]`, so the motor lags are part of what it predicts. That's how it gets ahead of the sluggish right motor (τ = 0.8 s) instead of reacting late.

- **Horizon:** 15 steps of 0.1 s, so 1.5 s of look-ahead.
- **Cost:** squared distance to reference points that walk along the path ahead of the robot, a small heading term, a heavier weight on the final step, and penalties on duty size and duty change.
- **Constraints:** every duty stays between −1 and 1.
- **Solver:** the nonlinear model is linearised along the previous plan. The box-constrained QP that comes out is solved with an accelerated projected-gradient method (FISTA), warm-started from the shifted plan. No Optimization Toolbox, and a whole lap simulates in under a second.

We expected it to be fussy about tuning. It wasn't, at least here. With N anywhere from 10 to 20, a position weight from 20 to 80, or a smoothing weight from 0.05 to 1.0, RMS path error on the square stays between 8 and 10 mm.

---

## The app

```matlab
cd main/day7
RobotNavigatorApp
```

RUN plays one controller. RACE puts PI and MPC on the same course at the same time, which is the fastest way to see the difference. The orange ghost is where the robot believes it is; give it a worn wheel and you can watch the ghost and the real robot drift apart. The pink dots are the MPC's plan for the next 1.5 s.

You can change the course (square, slalom, warehouse, figure 8), the right motor's lag and strength, encoder resolution, tick noise, wheel wear, the MPC horizon and the PI gains. There's also a timeline scrubber, playback from 0.5x to 8x, a follow camera and a snapshot button.

| Steering from odometry with a worn wheel | Follow camera with the MPC's plan |
|---|---|
| ![odometry drift](main/day7/results/app_odometry_drift.png) | ![follow camera](main/day7/results/app_follow_figure8.png) |

---

## Full scenario study

`main/day6/runScenarios.m` runs 19 scenarios, changing one thing at a time, and writes `main/day6/results/scenario_results.csv` plus the figures on this page.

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

### Caveats

- Some of the MPC's speed is unearned. The proportional navigation law slows for corners (it scales speed by `cos(heading error)`); the MPC doesn't. It really is tighter on the path, but the lap time isn't all down to better control.
- Goal error sits near 100 mm in every completed run. That's just the 0.10 m waypoint tolerance ending the run, which is why we judge accuracy by path error over the whole lap.
- Encoder quantisation is close to harmless, under 1 mm of odometry error per lap. Calibration is what hurts.
- It's a simulation. First-order motors, simple noise, nothing tested on hardware yet.

---

## How to run

```matlab
cd main/day6
mpc_full_simulation        % one run, settings at the top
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
  day7/                    RobotNavigatorApp and screenshots
```

There's one full simulation loop, `day6/src/simulateRobot.m`, built from the shared functions in `main/src`. The Day 6 scripts and the Day 7 app both call it, so they can't quietly drift apart. The tests check it against the Day 4 open-loop time (25.80 s), confirm that a near-perfect encoder (1e7 ticks/rev) reproduces the true path to under 1 µm, and confirm that MPC still beats PI.

## Development history

| Stage | Work |
|---|---|
| Day 1 | Kinematics, point navigation, heading-gain tuning |
| Day 2 | First-order motors, PWM, unequal motors |
| Day 3 | PI speed control. Drift in a 5 s straight-line test fell from 0.782 m to 0.083 m |
| Day 4 | Four-waypoint course with motors, PI on/off |
| Day 5 | Encoders driven by the motor simulation, encoder speed feedback |
| Refactor | Functions in `src/` with unit tests, `full_simulation.m` |
| Day 6 | Odometry navigation, path-tracking metrics, MPC, PI vs MPC scenario study |
| Day 7 | Interactive app |

## Where it could go next

- A learned correction to the MPC's model, for example a Gaussian process fitted to the gap between predicted and actual motion.
- Obstacles as state constraints in the MPC.
- The same controllers on a small real robot with real encoders.

## Authors
- Rubaiyat Mashrafi (https://github.com/rubaiyatmashrafi)
- Zhian Borumand
