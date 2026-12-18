# Spacecraft Attitude Estimation with Kalman Filter
Built for the ASEN 1030 final project at CU Boulder. The course required the slides and reflection; I published the code and write-up here on my own to share the work publicly.

## Table of Contents

* [Summary](#summary)
* [Importance](#importance)
* [Example Outputs](#example-outputs)
* [How It Works](#how-it-works)
  * [Attitude Representation (Quaternions)](#attitude-representation-quaternions)
  * [Simulation Specifications (User Specified)](#simulation-specifications-user-specified)
  * [Kalman Filter](#kalman-filter)
* [Usage](#usage)
* [Limitations](#limitations)
* [Sources](#sources)
* [AI Assistance Note](#ai-assistance-note)

## Summary

A MATLAB simulation that estimates a spacecraft's orientation by combining two imperfect sensors, a star tracker and gyroscope, with an error-state Kalman filter. Neither sensor alone can be used for a good long-term estimate: the star tracker is noisy but drift-free, and the gyroscope is smooth but its bias accumulates into unbounded drift. The filter combines the measurements from both sensors and outputs a much more accurate estimate of true spacecraft attitude.

## Importance

Spacecraft and satellites need to know their orientation at all times: solar panels must face the Sun, and instruments must stay pointed towards their targets. Real attitude determination systems pair an absolute attitude sensor (such as a star tracker) with an inertial sensor (such as a gyroscope), and use a state estimator like a Kalman filter to combine them into an estimate more accurate than either sensor alone.

## Example Outputs
The following outputs are for a 2.5 hour simulation with default sensors, angular velocity of [0.003, 0.005, 0.002] rad/s, and default initial true attitude (see [Simulation Specifications](#simulation-specifications-user-specified)) while the Kalman filter starts with a random error (see [Kalman Filter](#kalman-filter)). These outputs show how the estimation of the true attitude and gyroscope bias compare to the true values. While the Kalman Filter estimation starts with large error, it quickly snaps on to an accurate estimate of the true attitude while the gyroscope estimate slowly drifts further away from the true attitude. The filter also estimates the gyroscope's bias, the offset that causes the gyro-only estimate to drift. Overall, starting from a 104° initial attitude error, the Kalman filter's error fell to 6.5 arcsec (about 1.81e-3°) by the end of the run, while the gyro-only error grew to 7,304 arcsec (about 2°).

### Progression of True Attitude vs. Sensor Estimation vs. Kalman Filter Estimation
![Progression of True Attitude vs. Sensor Estimation vs. Kalman Filter Estimation](attitude_animation.gif)

### Kalman Filter Estimation of Gyro Bias vs. Time
![Kalman Filter Estimation of Gyro Bias vs. Time](Gyro_Bias.png)

### Attitude Estimation Error vs. Time
![Attitude Estimation Error vs. Time](Attitude_Error.png)

### Simulation Specs and Results Summary
```
---- SIMULATION SPECS ----
Duration: 2.5 hours | Time step: 1.0 s | Tracker interval: 8.0 s
Tracker noise: 3.00 arcsec | Gyro noise: 0.0206 arcsec/s^0.5 | Gyro RW: 2.06e-05 arcsec/s^1.5
Initial gyro bias: [0.5 0.5 0.5] arcsec/s
Angular velocity: [0.003 0.005 0.002] rad/s
True initial quaternion [w x y z]: [1 0 0 0]
Kalman initial attitude error: 104.21 deg
Settle time skipped for averages: 400 s

 ---- RESULTS (2.5 hour simulation) ----
Final Error:   Gyro 7304.1 arcsec | Kalman 6.5 arcsec
Steady State Average Error: Gyro 3816.4 arcsec | Kalman 162.2 arcsec
Worst-case (steady state): Gyro 7304.1 arcsec | Kalman 1968.7 arcsec
Final gyro bias estimate error: 4.82e-02 arcsec/s
Improvement: Kalman is 23.5x more accurate than gyro-only (steady state)
```

## How It Works

### Attitude Representation (Quaternions):
Attitude is stored as a unit quaternion instead of Euler angles. Euler angles can lose a degree of freedom (called gimbal lock) when two rotation axes line up, while a unit quaternion represents any 3D rotation as an angle about an axis without that problem. Each time step, the attitude is updated by multiplying by the small rotation from the angular velocity, then renormalized to unit length so numerical error doesn't build up. The simulation also uses quaternion conjugates to measure the difference between two attitudes (the error), and converts quaternions to rotation matrices to draw the 3D animation.

### Simulation Specifications (User Specified):
The first prompt sets the simulation length, from 0.5 to 720 hours. The 720-hour (one month) upper limit comes from the source for the gyroscope's noise data (Sedlak), which only states that the noise characteristics hold for up to one month. Then for the following categories the user can choose between default, custom, or random values:
- Initial True Attitude: The default is the identity quaternion [1, 0, 0, 0]. Random and custom quaternions are normalized to unit length before any calculations.
- Angular Velocity (Constant): User defined or random, there is no default. The user can enter a custom 3D angular velocity in radians per second or choose a random one, where each axis is drawn from a normal distribution with a standard deviation of 0.001 rad/s. The angular velocity stays constant for the whole simulation.
- Sensors: The user can choose the default or custom values.
  - Default:
    - Star Tracker (CT-601): 3 arcsec angular noise, one measurement every 8 seconds.
    - Gyroscope (DRIRU-II-class):
      - Noise: 0.0206 arcsec/s<sup>1/2</sup>
      - Initial bias: 0.5 arcsec/s on each axis
      - Bias random walk: 2.06e-5 arcsec/s<sup>3/2</sup>, which produces the slow drift seen in real gyroscopes
  - Custom: Every value above can be replaced with the user's own, entered in the same units.

### Kalman Filter
The filter is an error-state Kalman filter based on Solà's *Quaternion Kinematics for the Error-State Kalman Filter*, reduced to the case of only a star tracker and a gyroscope. Instead of estimating the full attitude directly, it tracks the small *error* in its attitude estimate along with the gyroscope's bias. That gives 6 states: 3 attitude-error angles and 3 gyro-bias values (one per axis).

**Predict (every 1 second):**
1. The gyroscope reading is corrected by the filter's current bias estimate, and the result is used to propagate the filter's attitude quaternion forward.
2. The 6x6 covariance matrix, which tracks how uncertain the filter is, is propagated forward with the error-state transition matrix. It grows by the process noise, which comes from the gyroscope's noise and its bias random walk.

**Update (every 8 seconds, when the star tracker reports):**
1. The filter finds the attitude difference between its prediction and the star tracker measurement, using the quaternion conjugate and taking the shortest rotation.
2. The Kalman gain weighs how much to trust the star tracker versus the gyroscope prediction, based on the covariance and the star tracker's 3 arcsec noise.
3. The gain is applied to correct both the attitude and the bias estimate, and the covariance is updated using the Joseph form, which keeps it symmetric and numerically stable.

**Tuning and starting conditions:**
- The covariance starts at about 1° of attitude uncertainty and 1 arcsec/s of bias uncertainty per axis, and the bias estimate starts at zero (the filter doesn't know the gyro's bias).
- The user can start the filter knowing the true initial attitude, or with a random error of up to 180°. The example outputs use the second option, starting 104.21° off.
- Because the filter assumes about 1° of error at the start, the large starting error is a harder test than it was designed for. In the example run it still converged, and by the end of the 2.5 hours the error was 6.5 arcsec.

## Usage
Requires MATLAB (no toolboxes needed beyond base MATLAB)
1. Open `Attitude.m` and run it
2. Follow and answer the prompts mentioned in [Simulation Specifications](#simulation-specifications-user-specified) and [Kalman Filter](#kalman-filter)
3. The program automatically outputs all figures and the summary shown in [Example Outputs](#example-outputs). The gif of the true attitude animation is saved into an images/ folder.

## Limitations
- The angular velocity is constant and there are no torques or spacecraft dynamics, unlike a real spacecraft
- The star tracker is modeled as a direct quaternion measurement with white gaussian noise. It doesn't account for external factors such as outages or blinding from the Sun/Earth.
- Results come from simulated data, not flight or hardware data.
- The gyroscope model includes only noise, an initial bias, and bias random walk. Scale-factor error, axis misalignment, and temperature effects are not modeled.
- The sensor noise isn't seeded, so every run differs, and the results shown are from one run, not a Monte Carlo study.
- The printed averages start at a fixed 400 second steady state cutoff and still include part of the filter's convergence from the large starting error, so they understate its performance.

## Sources
[1] K. Chamberlin and T. Correll, "The SWAS, TRACE, and WIRE Attitude Control Hardware Design," in Proc. 11th Annu. AIAA/USU Conf. Small Satellites, Logan, UT, USA, 1997.

[2] Ball Aerospace & Technologies Corp., "CT-601 High Accuracy Star Tracker," Datasheet, Boulder, CO, USA.

[3] J. A. Hashmall, M. Radomski, and J. Sedlak, "On-Orbit Calibration of Satellite Gyroscopes," in Proc. AIAA/AAS Astrodynamics Specialist Conf., Denver, CO, USA, Aug. 2000, Paper AIAA-2000-4244.

[4] J. Sedlak, J. Hashmall, and V. Airapetian, "Comparison of On-Orbit Performance of Rate Sensing Gyroscopes," in Proc. Int. Symp. Spaceflight Dynamics, Biarritz, France, Jun. 2000.

[5] J. Solà, "Quaternion kinematics for the error-state Kalman filter," Nov. 2017, arXiv:1711.02508.

## AI Assistance Note
Claude was used to clarify my conceptual understanding of quaternions and the Kalman filter before I started implementing them in my code. Furthermore, I used Claude to learn how to implement the animation required by the Spacecraft Attitude plot, assist with debugging the project, suggest areas of improvement to produce a more well-rounded project, and help edit this README. The structure of my code and implementation of the necessary math are all mine, based on the sources I have cited.





