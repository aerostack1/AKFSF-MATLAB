# Quantum Sensors for Space Vehicle Navigation

**Can quantum inertial sensors make rockets navigate better when satellite navigation (GNSS) is lost, and by how much?**
This project answers that question with an open, reproducible simulation of a rocket flying to orbit.

![Before / after: navigation error with today's sensors vs quantum sensors](docs/before_after.png)

## Before vs after at a glance

The table shows the error in the rocket's position estimate at the end of the simulated flight (T+650 s). GNSS was lost at T+75 s.

| Mission | **Before:** today's sensors | **After:** quantum sensors | **After:** quantum sensors + precise launch alignment |
|---|---|---|---|
| R4: 51.6° orbit, biased sensors | 4.4 km | 2.3 km (**2× better**) | 85 m (**50× better**) |
| R2: 28.5° orbit | 7.3 km | 2.2 km (**3× better**) | 86 m (**85× better**) |

**Bottom line:** quantum sensors alone roughly halve the error. The big gain (50-85×) comes only when they are paired with updated navigation software and a precise measurement of the rocket's pointing direction at launch.

---

## 1. What problem are we solving, and why does it matter?

- **Rockets navigate with two sources:** satellite navigation (GNSS, such as GPS) and inertial sensors, which measure acceleration and rotation.
- **GNSS is not always available.**
  - Export rules switch civilian receivers off above 18 km altitude and 515 m/s, which a rocket passes about 75 s after launch.
  - Signals can also be jammed or spoofed, and they don't exist beyond Earth orbit.
- **Without GNSS, errors grow.** The rocket relies on inertial sensors alone, and small sensor errors pile up into **kilometres** of position error by the time it reaches orbit.
  - That puts orbit accuracy, fuel margins and collision avoidance at risk.
- **Quantum sensors are a candidate fix.** Cold-atom interferometers measure motion using atoms cooled to near absolute zero, and they promise far smaller errors than today's sensors.
  - **The open question:** how much would they actually improve navigation on a space vehicle?
- **Little published data exists.** The literature has laboratory results and vendor claims, but almost no open, mission-level models that show what the sensor improvement means for a real flight. This project provides one.

## 2. How are we answering it?

![Simulated ascent](rocket_R1.gif)

1. **Simulated flight.** A two-stage rocket flies from the launch pad to a 200 km orbit.
   - The model includes thrust, drag, gravity, guidance, Earth rotation, and realistic sensor errors.
2. **Navigation software.** A navigation filter combines GNSS and inertial sensors, as on real launch vehicles.
   - It's the industry-standard 15-state "INS/GNSS error-state Kalman filter".
3. **Verified starting point.** The simulator is a MATLAB port of an open-source simulator by Dr. Steven Dumble.
   - Its results match the original C++ code in every printed digit, so the baseline is trustworthy.
4. **Controlled before/after experiment.** We ran the same flight, with the same random conditions and the same GNSS loss at T+75 s, under three settings:
   - **Before:** today's tactical / MEMS-grade inertial sensors.
   - **After:** quantum-grade sensors, modelled as *perfect* measurements of acceleration and rotation, with the navigation software retuned to trust them.
   - **After + alignment:** the same, plus a precise measurement of the rocket's pointing direction at liftoff.

   Modelling the sensors as perfect gives the **best case**, an upper limit on what quantum sensing could deliver.

## 3. Results and conclusions

1. **Quantum sensors help, but alone the gain is modest: about 2-3×.** Errors still grow to more than 2 km.
   - Even a perfect sensor can't correct mistakes the rocket started with. The main one is a small error (about 0.3°) in knowing which way it was pointing at launch.
2. **Launch alignment becomes the deciding factor.** With quantum sensors *and* precise alignment, the error drops from 4.4 km to 85 m, a **50-85× improvement**.
3. **The navigation software must be upgraded too.** If you install better sensors but keep the old software settings, the results are no better, and in one case worse. The software has to be retuned to the new sensors.
4. **Confidence reporting needs attention.** In the best case, the software becomes *over-confident*: it reports about 20 m of uncertainty when the real error is about 85 m. Before flight use, it would need to report its uncertainty honestly.

**Caveats:** these are best-case numbers, not predictions.
- The sensors were idealised as perfect.
- The gravity model is simplified.
- Each case is a single simulated flight.

## 4. Logical next steps

1. **Use a realistic quantum sensor model.** Replace "perfect" with published performance figures: drift, measurement rate, dead time, and behaviour under 3-6 g and launch vibration. This turns the upper bound into a realistic estimate.
2. **Study hybrid designs.** Pair quantum sensors with conventional ones, which handle the violent launch phase better.
3. **Attack the alignment problem.** It's now the largest error source. Evaluate star trackers, and pre-launch alignment using the quantum gyroscope itself.
4. **Build statistical confidence.** Run hundreds of flights per case (Monte Carlo) and sweep sensor quality to find out *how good a sensor must be* to meet a mission requirement.
5. **Increase realism.** Add Earth's true gravity field, and calibrate the software's self-reported confidence.
6. **Validate and publish.** Compare against hardware or flight data, and release the dataset to address the shortage of published models.

---

## Try it yourself (MATLAB, no toolboxes)

```matlab
setup_akfsf                  % add the project to the path
run_rocket_sim(4)            % watch the R4 ascent animated
quantum_imu_test             % run the before/after study (prints the table, draws comparison plots)
make_before_after_chart      % regenerate docs/before_after.png
```

The technical details (simulator options, profiles, code structure and verification against the C++ original) are in [docs/TECHNICAL.md](docs/TECHNICAL.md).

## Credits and license

- **Original simulator:** this work builds on the open-source **AKFSF simulator** by **Dr. Steven Dumble**, developed for the Technitute course *Advanced Kalman Filtering and Sensor Fusion*. The rocket model, sensors and navigation filter are his design.
- **This repository adds:**
  - the MATLAB port,
  - the quantum sensing study,
  - the before/after analysis.
- **Removed:** the original 2D car simulator (the course's LKF/EKF/UKF exercises), to keep the focus on space vehicle navigation.
- **License:** GNU GPL v3, unchanged from the original (see [LICENSE](LICENSE)).
