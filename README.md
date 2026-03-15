# Complete Missile Guidance Simulation

A 3D missile-target engagement simulation built from scratch in MATLAB, implementing three classical guidance laws (PN, APN, OGL) with realistic seeker, guidance filter, and autopilot models. The simulation includes Monte Carlo analysis for statistical miss distance evaluation and CEP computation.

**Author:** Emircan Surucu  
**Reference:** P. Zarchan, *Tactical and Strategic Missile Guidance*, 6th Edition, AIAA, 2012  
**Units:** ft, ft/s, ft/s² (following Zarchan convention), g = 32.2 ft/s²

---

## Motivation

Most missile guidance textbooks and courses present guidance laws in idealized conditions — perfect sensors, zero lag, no noise. Real guidance systems operate in a very different environment: seeker measurements are noisy, the autopilot introduces lag, actuators saturate, and targets maneuver unpredictably.

This project bridges the gap between textbook theory and realistic simulation. Every engagement runs through the full guidance pipeline: the seeker measures the line-of-sight angle with noise and gimbal limitations, the guidance filter estimates the LOS rate from those noisy measurements, the guidance law computes an acceleration command, and the autopilot applies that command with realistic lag and saturation constraints. The goal is to see how each subsystem affects miss distance and to compare guidance law performance under realistic conditions.

---

## What This Simulation Does

The simulation models a 3D engagement between a constant-speed missile and a maneuvering target. At each time step, the following sequence executes:

First, the **target** propagates forward at constant speed with a configurable maneuver (pull-up, horizontal weave, or vertical weave). The maneuver changes the target's flight-path angle, creating a time-varying LOS rate that the missile must track.

Then, the **engagement geometry** module computes all relative quantities between missile and target: range, closing velocity, LOS azimuth and elevation angles, LOS rates in both channels, and a time-to-go estimate. The 3D LOS rates are derived from the vector cross product of relative position and relative velocity, decomposed into azimuth and elevation components.

The **seeker** model simulates the physical sensor that tracks the target. It includes a first-order gimbal lag (the mechanical platform that points the sensor cannot respond instantaneously), a field-of-view limit (if the target leaves the seeker's visible cone, tracking is lost), and Gaussian measurement noise on the LOS angle.

The **guidance filter** takes the noisy LOS angle measurements from the seeker and produces a clean estimate of LOS rate. This is implemented as a dual-channel alpha-beta filter with configurable gains. The filter's alpha parameter controls the tradeoff between noise rejection and tracking responsiveness — high alpha means fast response but noisy output, low alpha means smooth output but slow response.

The **guidance law** computes the lateral acceleration command. Three laws are implemented:

- **Proportional Navigation (PN)** is the baseline. Acceleration is proportional to the closing velocity and LOS rate: `a_cmd = N' * Vc * lambda_dot`. It does not use any knowledge of target maneuver. Simple, robust, but requires high acceleration at the end of engagement against maneuvering targets.

- **Augmented Proportional Navigation (APN)** adds a feedforward term that compensates for known or estimated target maneuver: `a_cmd = N' * Vc * lambda_dot + (N'/2) * nT`. This produces a flatter acceleration profile and reduces the peak acceleration required near intercept. The augmentation term is applied only in the maneuver direction (elevation channel for pull-up targets).

- **Optimal Guidance Law (OGL)** is derived from minimizing the integral of acceleration squared (total energy) subject to zero miss distance. The result is `a_cmd = 3 * ZEM / t_go^2`, where ZEM (Zero Effort Miss) is the projected miss distance if no further corrections are made. OGL with N'=3 is mathematically equivalent to APN with N'=3, connecting the heuristic and optimal approaches.

The **missile dynamics** module applies a first-order autopilot lag (the achieved acceleration ramps toward the commanded value with time constant tau) and acceleration magnitude saturation (the missile cannot exceed its structural g-limit). This is important because in ideal simulations guidance commands can grow very large near intercept; the saturation ensures physically realistic behavior.

Finally, the **missile kinematics** module updates the heading angles and position based on the achieved acceleration, and the loop terminates when the closing velocity becomes negative — meaning the missile has passed the closest point of approach. The range at that moment is the miss distance.

---

## Project Structure

```
missile_guidance_sim/
├── main.m                    Runs all analysis scenarios
├── sim_engine.m              Core simulation loop for one engagement
├── target_update.m           Target dynamics (constant speed + maneuver)
├── engagement_geometry.m     3D relative quantities (R, Vc, LOS angles/rates, tgo)
├── seeker_model.m            Gimbal lag, FOV check, noise injection
├── guidance_filter.m         Alpha-beta filter (dual channel: azimuth + elevation)
├── guidance_law.m            PN / APN / OGL (selectable)
├── missile_dynamics.m        Autopilot first-order lag + acceleration saturation
├── missile_update.m          Missile kinematic propagation
├── monte_carlo_run.m         Monte Carlo wrapper with parameter randomization
├── plot_results.m            Standard analysis plots
└── README.md
```

Each module is a standalone function with clearly defined inputs and outputs. This makes it straightforward to swap components (for example, replacing the alpha-beta filter with a Kalman filter) or to add new guidance laws without touching the rest of the code.

---

## Analysis Sections in main.m

**Section 1 — Guidance Law Comparison:** Runs PN, APN, and OGL on the same scenario (3g target maneuver, -20° heading error) and plots trajectories, achieved acceleration profiles, and range vs time side by side. This shows the fundamental difference in how each law distributes its acceleration effort over the engagement.

**Section 2 — Seeker Noise Effect:** Compares three cases using APN: an ideal seeker (zero noise), a noisy seeker with moderate filtering (alpha=0.5), and a noisy seeker with aggressive filtering (alpha=0.9). The acceleration plots show the noise-smoothing tradeoff clearly — aggressive filtering passes more noise through to the acceleration command, while moderate filtering produces smoother commands at the cost of slightly more lag.

**Section 3 — Autopilot Lag Effect:** Sweeps the autopilot time constant from 0 (ideal, instant response) through 0.1, 0.3, and 0.5 seconds with no seeker noise, isolating the pure effect of actuation delay on the achieved acceleration profile and miss distance.

**Section 4 — Monte Carlo Analysis:** Runs 200 randomized engagements per guidance law. Heading error is randomized as Gaussian, target maneuver level as uniform, and autopilot time constant with a small tolerance band. For APN and OGL, the target maneuver estimate tracks the true value (modeling a well-designed estimator). Output includes miss distance histograms, boxplot comparison, and CEP for each law.

**Section 5 — 3D Visualization:** A single APN engagement with heading errors in both azimuth and elevation and a 5g pull-up target, producing 3D trajectory, 2D projection, range, commanded vs achieved acceleration, and LOS rate plots.

---

## Key Observations from Results

OGL consistently achieves the lowest CEP (~2.2 ft) compared to PN (~4.6 ft) and APN (~4.4 ft). This is expected since OGL minimizes total energy expenditure and uses full knowledge of the target maneuver through the ZEM formulation.

The seeker noise analysis demonstrates the fundamental filter design tradeoff. Increasing the filter alpha from 0.5 to 0.9 makes the system more responsive to actual LOS rate changes but also amplifies sensor noise into the acceleration command. An interesting side effect is visible in the commanded vs achieved comparison: the autopilot lag acts as an unintentional low-pass filter, naturally smoothing out high-frequency noise before it reaches the airframe.

The autopilot lag analysis shows that increasing tau from 0 to 0.5 seconds degrades miss distance. The lag prevents the missile from executing corrections quickly enough during the final seconds of the engagement, when precision matters most.

PN and APN show similar performance under these conditions (3g maneuver with 30g missile capacity — a large acceleration advantage). The real benefit of APN becomes apparent against more aggressively maneuvering targets where the acceleration margin is tighter.

---

## How to Run

Open MATLAB, navigate to the `missile_guidance_sim` folder, and run main.m

All five analysis sections execute sequentially and produce approximately 11 figures. The Monte Carlo section takes about 30-60 seconds depending on the machine. All configuration parameters are defined in the `cfg` struct at the top of `main.m`.

---

## Default Configuration

The engagement geometry follows Zarchan's Chapter 2 defaults: missile starting at the origin with 3000 ft/s speed, target at 40000 ft downrange moving toward the missile at 1000 ft/s in a head-on configuration. The missile has a 30g structural acceleration limit and a 0.2-second autopilot time constant. The seeker operates with a 30-degree half-angle FOV, 0.1-second gimbal time constant, and 1 milliradian RMS measurement noise. The alpha-beta guidance filter samples at 100 Hz with alpha=0.5 and beta derived from the optimal relation beta = alpha^2 / (2 - alpha). Navigation ratio is N'=4 for PN and APN; OGL uses its inherent optimal N'=3.

For Monte Carlo runs, heading error is Gaussian with mean -20° and standard deviation 5°, target maneuver is uniform around 3g with ±2g spread, and autopilot tau varies by ±0.05 seconds to model manufacturing tolerance. 200 runs are executed per guidance law by default.

---

## Dependencies

MATLAB R2020b or later. No additional toolboxes are required.
