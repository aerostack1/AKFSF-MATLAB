# Technical details

This is a MATLAB port of the 3D two-stage booster ascent simulator from the Technitute **AKFSF** C++ simulator, by Dr. Steven Dumble. It includes the 15-state INS/GNSS error-state EKF. The original 2D car simulator (LKF/EKF/UKF course exercises) has been removed from this repository.

- **Plain MATLAB, no toolboxes.** Code is organised in packages (`+rocket`, `+util`).
- **Same random numbers as C++.** `util.MT19937` reproduces `std::mt19937`, and the libstdc++ normal and uniform distributions are reproduced too, including GCC's right-to-left argument evaluation order. As a result, the MATLAB runs give the same results as the C++ binaries.
- **Octave:** it also runs in GNU Octave (tested with 10.3), only more slowly.

## Quick start

```matlab
setup_akfsf
run_rocket_sim(1)                             % R1 animated ascent (Earth-fixed view, 10x speed)
run_rocket_sim(4, 'EarthFixed', false)        % R4 in the inertial (LCI) frame
run_rocket_sim(1, 'GifFile', 'rocket_R1.gif') % record the animation to a GIF
results = run_rocket_headless(1:4);           % events, final orbit, filter statistics
verify_all                                    % compare with the C++ reference results
quantum_imu_test                              % before / after quantum sensing study (R2, R4)
quantum_imu_test(true)                        % ... plus the full results plots for every case
make_before_after_chart                       % regenerate docs/before_after.png
```

When a run finishes, `rocket.plotResults` draws the post-run plots: trajectory, errors with ±3σ bounds, and position NEES. The returned `log` struct holds the full truth, estimate and covariance history.

### Options

| Function | Options (name/value) |
|---|---|
| `run_rocket_sim(profile, ...)` | `'Display'` (true), `'Speed'` (10), `'EarthFixed'` (true), `'PlotResults'` (true), `'MaxFrames'` (Inf), `'GifFile'` (''), `'GifEvery'` (2), `'GifDelay'` (0.05) |
| `run_rocket_headless(profiles)` | returns a struct array with `profile`, `stats`, `log` |
| `quantum_imu_test(full_plots, make_plots)` | returns `profile`, `case`, `log` for each run |

### Keys (click the figure first)

| Key | Action |
|---|---|
| `1`-`4`, `F1`-`F4` | select rocket profile R1-R4 |
| space | pause / resume |
| `r` | reset |
| `[` / `]` | slower / faster |
| `+` / `-` | zoom in / out (x1.5, from 200 m to 8000 km) |
| `f` | toggle Earth-fixed / inertial frame |
| `q` / Esc | quit |

## Rocket profiles

| Profile | Description |
|---|---|
| R1 | GNSS + IMU, due east (28.5° inclination) |
| R2 | CoCom-limited GNSS (silent above 18 km and 515 m/s, about T+75 s) |
| R3 | Degraded GNSS (10 m noise, 5% multipath) + biased MEMS IMU |
| R4 | Capstone: 45° azimuth (51.6° inclination), CoCom GNSS + biased IMU |

The frame is Launch-Centred Inertial: X up at the pad at T+0, Y downrange, Z crossrange left.

## Quantum sensing study

`tests/quantum_imu_test.m` runs R2 and R4 under four cases:

| Case | Sensors | Filter tuning | Alignment |
|---|---|---|---|
| A | baseline MEMS / tactical IMU | default | default (0.3° azimuth, 0.05° tilt) |
| B | perfect (no noise or bias) | default | default |
| C | perfect | process noise and bias priors reduced to quantum-grade levels | default |
| D | perfect | as C | near-perfect |

Results (single run per case, same random seed):

| Profile | Case | Position RMSE | Final \|e\| | Final 3σ | Vel RMSE | Att RMSE | Mean NEES |
|---|---|---|---|---|---|---|---|
| R2 | A | 3451 m | 7254 m | 138.7 km | 13.63 m/s | 1.52° | 0.36 |
| R2 | B | 3168 m | 8148 m | 138.9 km | 18.63 m/s | 0.78° | 0.41 |
| R2 | C | 1028 m | 2232 m | 6.9 km | 4.01 m/s | 0.17° | 6.0 |
| R2 | D | 51 m | 86 m | 22 m | 0.15 m/s | 0.0002° | 11780 |
| R4 | A | 2230 m | 4369 m | 143.5 km | 8.96 m/s | 1.19° | 0.37 |
| R4 | B | 3628 m | 9380 m | 143.8 km | 21.20 m/s | 0.78° | 0.42 |
| R4 | C | 1059 m | 2315 m | 7.0 km | 4.17 m/s | 0.17° | 5.6 |
| R4 | D | 51 m | 85 m | 22 m | 0.16 m/s | 0.0002° | 11773 |

### Interpretation

- **B vs A:** the covariance is driven by the filter's process noise, not by the real sensor, so a perfect IMU changes nothing until the filter is retuned. The R4 error is even worse, probably because bias states fitted to GNSS noise before the cutoff are then applied to a bias-free IMU.
- **C:** the attitude error freezes at the alignment residual once GNSS is lost. A perfect gyro propagates attitude exactly but can't observe the initial error. That tilt, times the thrust acceleration, drives the position error.
- **D:** errors are about 85 m, but the filter is badly overconfident (NEES of about 11,800 against an expected 3). The likely causes are the position and velocity error left at GNSS loss and mechanisation differences between the filter and the truth model. With near-zero process noise, the filter models neither.
- **Optimistic in one way:** the truth model and the filter share the same inverse-square gravity (no J2), so gravity-model error is zero here.

## Folder structure

```
setup_akfsf.m            add to path, print usage
run_rocket_sim.m         rocket simulator (interactive figure, optional GIF recording)
run_rocket_headless.m    AKFSF-Rocket-Headless equivalent
+rocket/   Rocket (vehicle + guidance), GnssSensor3D, ImuSensor, NavFilter (15-state EKF),
           Simulation, loadProfile, default*Params, constants, Viewer, plotResults
+util/     MT19937 + normal/uniform distributions, RMSE/mean, ellipse/circle generation,
           quaternion and rotation helpers
tests/     verify_all.m, cpp_reference.m (C++ reference results),
           quantum_imu_test.m, make_before_after_chart.m
docs/      before_after.png, this file
```

## C++ → MATLAB mapping

| C++ | MATLAB |
|---|---|
| `main.cpp` (SDL loop, key handling) | `run_rocket_sim.m` |
| `display.cpp/.h` (SDL rendering) | `+rocket/Viewer.m` |
| `rocket.cpp/.h` | `+rocket/Rocket.m`, `+rocket/defaultRocketParams.m`, `+rocket/constants.m`, `+rocket/earthRotationVectorLCI.m`, `+rocket/padInertialVelocityLCI.m` |
| `rocket_sensors.cpp/.h` | `+rocket/GnssSensor3D.m`, `+rocket/ImuSensor.m` |
| `rocket_nav_filter.cpp/.h` | `+rocket/NavFilter.m` |
| `rocket_simulation.cpp/.h` | `+rocket/Simulation.m`, `+rocket/defaultSimParams.m` |
| `rocket_profiles.cpp/.h` | `+rocket/loadProfile.m` |
| `rocket_headless.cpp` | `run_rocket_headless.m` |
| `utils.cpp/.h`, Eigen, `std::mt19937`, `<random>` | `+util/*.m`, built-in matrices |

## Verification against the C++ original

`tests/verify_all.m` re-runs R1-R4 and compares the results with those from the original C++ sources (built with GCC + Eigen). The flight events, final orbit and filter statistics are identical to `AKFSF-Rocket-Headless` in every printed digit:

| Profile | Pos RMSE X / Y / Z | Vel RMSE | Att RMSE | GNSS used / rejected | Mean NEES |
|---|---|---|---|---|---|
| R1 | 2.08 / 1.54 / 2.25 m | 0.436 m/s | 0.80° | 650 / 0 | 3.2 |
| R2 | 587 / 83 / 3400 m | 13.63 m/s | 1.52° | 76 / 0 | 0.36 |
| R3 | 3.16 / 3.04 / 4.66 m | 0.718 m/s | 0.72° | 611 / 39 | 2.9 |
| R4 | 451 / 446 / 2137 m | 8.96 m/s | 1.19° | 76 / 0 | 0.37 |

The nominal flight: MECO at T+146.9 s and 83.9 km altitude, max-Q of 40.7 kPa at T+66.2 s, SECO at T+429.0 s, and a 198.5 × 202.0 km orbit at 28.50° inclination with 11.9 t of propellant left.

## Differences from the C++ version

- **Rendering:** MATLAB graphics replace SDL, so the display is close but not pixel-identical. The rocket is drawn as a simple body line with a plume.
- **Frame rate:** display speed depends on the machine. Simulation time steps are the same as in C++.

## MATLAB vs Octave

- **MATLAB:** R2016b or later. `make_before_after_chart` uses `exportgraphics`, which needs R2020a or later.
- **Octave:** works (verified with 10.3), but classdef is slow there. A headless rocket run takes about 1 minute.
