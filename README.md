# Advanced Kalman Filtering and Sensor Fusion Simulation (MATLAB port)

A self-contained MATLAB port of the Technitute **AKFSF** C++ simulator: the 2D car course simulator
(LKF / EKF / UKF exercises and capstone) and the 3D two-stage booster ascent add-on
with its 15-state INS/GNSS error-state EKF.

![AKFSF car simulation](AKFSF-Simulation.gif)

![AKFSF rocket simulation, profile R1](rocket_R1.gif)

* Plain MATLAB, no toolboxes. Code is organised in packages (`+car`, `+rocket`, `+filters`, `+util`).
* MATLAB figures replace the SDL window.
* Random numbers are bit-identical to the C++ build. `util.MT19937` reproduces `std::mt19937`, and
  the libstdc++ `uniform_real_distribution` / `normal_distribution` are reproduced too, including
  GCC's right-to-left argument evaluation order. As a result the MATLAB runs give the same RMSE
  numbers as the C++ binaries (see Verification below).
* It also runs in GNU Octave (tested with 10.3), only more slowly.

## Quick start

```matlab
cd AKFSF-MATLAB
setup_akfsf                                   % adds the project (and tests/) to the path

run_car_sim                                   % profile 1, default working filter (filters.KalmanFilter)
run_car_sim(5, 'ekf_answer')                  % profile 5 with the EKF answer
run_car_sim(9, 'ukf_answer', 'Speed', 4)      % capstone, 4x speed
log = run_car_sim(8, 'ekf_answer', 'Display', false);   % headless: prints and returns RMSE stats

run_rocket_sim(1)                             % R1 animated ascent (Earth-fixed view, 10x speed)
run_rocket_sim(4, 'EarthFixed', false)        % R4 in the inertial (LCI) frame
results = run_rocket_headless(1:4);           % like AKFSF-Rocket-Headless: events, final orbit, stats

verify_all                                    % re-run everything and compare with the C++ results
verify_all(false)                             % car only (fast)
```

When a run finishes (or when you quit the window), `car.plotResults` / `rocket.plotResults` draw the
post-run plots: trajectory, errors with ±3σ bounds, and NEES for the rocket. Turn them off with
`'PlotResults', false`. The returned `log` struct holds the full truth, estimate and covariance
history, so you can do your own analysis.

### Options

| Function | Options (name/value) |
|---|---|
| `run_car_sim(profile, filter, ...)` | `'Display'` (true), `'Speed'` (1), `'PlotResults'` (true), `'Quiet'` (false), `'MaxFrames'` (Inf) |
| `run_rocket_sim(profile, ...)` | `'Display'` (true), `'Speed'` (10), `'EarthFixed'` (true), `'PlotResults'` (true), `'MaxFrames'` (Inf), `'GifFile'` (''), `'GifEvery'` (2), `'GifDelay'` (0.05) |
| `run_rocket_headless(profiles)` | returns a struct array with `profile`, `stats`, `log` |

### Keys (click the figure first)

| Key | Car window | Rocket window |
|---|---|---|
| `1`-`9`, `0` | select car profile 1-9, 0 | switch to car profile |
| `F1`-`F4` | switch to rocket R1-R4 | select rocket profile R1-R4 |
| space | pause / resume | pause / resume |
| `r` | reset current profile | reset |
| `[` / `]` | slower / faster | slower / faster |
| `+` / `-` | zoom in / out | zoom in / out (x1.5, from 200 m to 8000 km) |
| `f` | - | toggle Earth-fixed / inertial frame |
| `q` / Esc | quit (close window) | quit |

## Selecting the active filter / doing the exercises

In C++ you copied `kalmanfilter_xxx_student.cpp` over `kalmanfilter.cpp`. Here every filter is a class
that you choose by name when you run the simulator:

| Name passed to `run_car_sim` | Class | C++ source |
|---|---|---|
| `'kalmanfilter'` (default) | `filters.KalmanFilter` | `kalmanfilter.cpp` (working file: LKF student + init line, `INIT_VEL_STD=15`, `ACCEL_STD=0.1`) |
| `'lkf_student'` / `'lkf_answer'` | `filters.LKFStudent` / `filters.LKFAnswer` | `kalmanfilter_lkf_*.cpp` |
| `'ekf_student'` / `'ekf_answer'` | `filters.EKFStudent` / `filters.EKFAnswer` | `kalmanfilter_ekf_*.cpp` |
| `'ukf_student'` / `'ukf_answer'` | `filters.UKFStudent` / `filters.UKFAnswer` | `kalmanfilter_ukf_*.cpp` |

You can also pass a filter object, a class name such as `'filters.MyFilter'`, or a function handle
that returns an object derived from `filters.KalmanFilterBase`.

The student files keep the `ENTER YOUR CODE HERE` gaps. Fill them in, either in the student file or in
`+filters/KalmanFilter.m`. The tuning constants (`ACCEL_STD`, `GPS_POS_STD`, `INIT_ON_FIRST_PREDICTION`,
...) are public properties, so you can also change them per instance, e.g.
`f = filters.create('ekf_answer'); f.ACCEL_STD = 0.5; run_car_sim(4, f)`.

Indices are 1-based (`state(1)=X, state(2)=Y, state(3)=psi, state(4)=V`), and lidar `id`s are kept
0-based as in C++. For the exercises themselves, see the task list in the original course
README: LKF 1-3, EKF 1-2, UKF 1-2 and the capstone on profiles 9 and 0.

### Car profiles
1 Constant velocity + GPS + gyro, zero ICs · 2 same with non-zero ICs · 3 constant speed · 4 variable
speed · 5-8 = 1-4 + lidar · 9 CAPSTONE · 0 CAPSTONE BONUS (no lidar data association).

### Rocket profiles
R1 GNSS + IMU, due east (28.5° incl.) · R2 CoCom-limited GNSS (silent after ~T+75 s) · R3 degraded
GNSS (10 m, 5 % multipath) + biased MEMS IMU · R4 CAPSTONE: 45° azimuth (51.6° incl.), CoCom + biased
IMU. The frame is Launch-Centred Inertial (X up at the pad at T+0, Y downrange, Z crossrange left).
The vehicle model, guidance, sensors and the navigation filter are the same as in the C++ add-on.

## Folder structure

```
AKFSF-MATLAB/
  setup_akfsf.m            add to path, print usage
  run_car_sim.m            car simulator (interactive figure or headless)
  run_rocket_sim.m         rocket simulator (interactive figure)
  run_rocket_headless.m    AKFSF-Rocket-Headless equivalent
  +car/      Simulation, Car, BicycleMotion, motion*.m, BeaconMap, GPS/Gyro/LidarSensor,
             loadProfile, defaultParams, vehicleState, Viewer (animation), plotResults
  +filters/  KalmanFilterBase, KalmanFilter (working file), LKF/EKF/UKF Student+Answer,
             create (selector), choleskyLower
  +rocket/   Rocket (vehicle + guidance), GnssSensor3D, ImuSensor, NavFilter (15-state EKF),
             Simulation, loadProfile, default*Params, constants, Viewer, plotResults
  +util/     MT19937 + normal/uniform distributions, wrapAngle, RMSE/mean, ellipse/circle
             generation, quaternion and rotation helpers
  tests/     verify_all.m, cpp_reference.m (C++ reference results)
  LICENSE    GPLv3 (unchanged from the original)
```

## C++ → MATLAB mapping

| C++ | MATLAB |
|---|---|
| `main.cpp` (SDL loop, key handling) | `run_car_sim.m`, `run_rocket_sim.m` |
| `display.cpp/.h` (SDL rendering) | `+car/Viewer.m`, `+rocket/Viewer.m` (MATLAB figures) |
| `simulation.cpp/.h` | `+car/Simulation.m`, `+car/defaultParams.m` |
| `main.cpp` profile setup | `+car/loadProfile.m` |
| `car.h` (Car, BicycleMotion, motion commands) | `+car/Car.m`, `+car/BicycleMotion.m`, `+car/motion*.m`, `+car/vehicleState.m` |
| `beacons.cpp/.h` | `+car/BeaconMap.m` |
| `sensors.cpp/.h` | `+car/GPSSensor.m`, `+car/GyroSensor.m`, `+car/LidarSensor.m` |
| `kalmanfilter.h` (KalmanFilterBase) | `+filters/KalmanFilterBase.m` |
| `kalmanfilter.cpp` | `+filters/KalmanFilter.m` |
| `kalmanfilter_{lkf,ekf,ukf}_{student,answer}.cpp` | `+filters/{LKF,EKF,UKF}{Student,Answer}.m` |
| `utils.cpp/.h` | `+util/*.m` |
| `rocket.cpp/.h` | `+rocket/Rocket.m`, `+rocket/defaultRocketParams.m`, `+rocket/constants.m`, `+rocket/earthRotationVectorLCI.m`, `+rocket/padInertialVelocityLCI.m` |
| `rocket_sensors.cpp/.h` | `+rocket/GnssSensor3D.m`, `+rocket/ImuSensor.m` |
| `rocket_nav_filter.cpp/.h` | `+rocket/NavFilter.m` |
| `rocket_simulation.cpp/.h` | `+rocket/Simulation.m`, `+rocket/defaultSimParams.m` |
| `rocket_profiles.cpp/.h` | `+rocket/loadProfile.m` |
| `rocket_headless.cpp` | `run_rocket_headless.m` |
| Eigen / `std::mt19937` / `<random>` | built-in matrices, `+util/MT19937.m`, `+util/normalSample.m`, `+util/uniformReal.m` |
| `CMakeLists.txt`, `data/Roboto-Regular.ttf` | not needed |

## Verification

`tests/verify_all.m` re-runs everything and compares it with results from the original C++ sources
(built with GCC + Eigen) for the answer filters. The default working file and the unfilled student files
were also spot-checked against C++ (e.g. profile 1 X RMSE 245.306 m for `kalmanfilter`, 123.154 m for
`ukf_student`).

* **Car**: all 30 answer-filter runs (LKF/EKF/UKF × profiles 1-9, 0) match the C++ RMSEs to the
  printed 3 decimals. The one exception is EKF/UKF on the capstone profile 9, where the filter partly
  diverges. There, last-bit floating-point differences give values within about 1 %. For example,
  EKF P9 X/Y RMSE is 61.12 / 70.16 m in MATLAB vs 61.07 / 70.44 m in C++.
  Example: EKF P8 = 0.188 / 0.248 m, 0.056°, 0.354 m/s in both.
* **Rocket**: the flight events, final orbit and filter statistics are identical to
  `AKFSF-Rocket-Headless` in every printed digit:

| Profile | Pos RMSE X / Y / Z | Vel RMSE | Att RMSE | GNSS used / rejected | Mean NEES |
|---|---|---|---|---|---|
| R1 | 2.08 / 1.54 / 2.25 m | 0.436 m/s | 0.80° | 650 / 0 | 3.2 |
| R2 | 587 / 83 / 3400 m | 13.63 m/s | 1.52° | 76 / 0 | 0.36 |
| R3 | 3.16 / 3.04 / 4.66 m | 0.718 m/s | 0.72° | 611 / 39 | 2.9 |
| R4 | 451 / 446 / 2137 m | 8.96 m/s | 1.19° | 76 / 0 | 0.37 |

  Nominal flight: MECO T+146.9 s at 83.9 km, max-Q 40.7 kPa at T+66.2 s, SECO T+429.0 s, orbit
  198.5 × 202.0 km at 28.50° inclination, 11.9 t of propellant left.

## Differences from the C++ version

* The rendering is MATLAB graphics: fonts, colours and layout are close to the SDL version but not
  pixel-identical. The rocket is drawn as a simple body line with a plume instead of the schematic
  outline. The window-scale command-line argument is not ported, because you can resize the figure.
* In the C++ version you switched filters by copying files. Here you pass the filter name, object or
  class instead (see above).
* Display frame rate depends on the machine. Simulation time steps are the same as in C++.

## MATLAB vs Octave notes

* The code is written for MATLAB (R2016b or later, for local functions in scripts/classdef and
  implicit expansion). It uses no Octave-only syntax.
* Octave works (verified with Octave 10.3), but classdef is slow there. A headless rocket run takes
  about 1 minute, and a car run takes 1-50 s. MATLAB is much faster.
* In Octave, the interactive figures work best with the `qt` toolkit. Key names for function keys can
  vary between graphics toolkits.

## Authors / License

This project was developed for the Technitute Course - Advanced Kalman Filtering and Sensor Fusion.
Developed and produced by **Dr. Steven Dumble**. This MATLAB port follows the original structure and
keeps the original license (GNU GPL v3, see `LICENSE`).
