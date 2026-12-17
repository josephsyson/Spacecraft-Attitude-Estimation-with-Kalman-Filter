# Spacecraft Attitude Estimation with Kalman Filter
Built for ASEN 1030 final project at CU Boulder. Includes the required project slides and reflection; however, the GitHub repository is my own addition to publicly share my work.

## Summary

A MATLAB simulation that estimates a spacecraft's orientation by combining two imperfect sensors, a star tracker and gyroscope, with an error-state Kalman filter. Neither sensor alone can be used for a good long-term estimate: the star tracker is noisy but drift-free, and the gyroscope is smooth but its bias accumulates into unbounded drift. The filter combines the measurements from both sensors and outputs a much more accurate estimate of true spacecraft attitude.

## Importance

Spacecraft and satellites need to know their orientation at all times: solar panels must face the Sun, and instruments must stay pointed towards their targets. Real attitude determination systems pair an absolute attitude sensor (such as star tracker) with an inertial sensor (such as a gyroscope) to combine two inaccurate sensors into a mathematical state estimator (such as a Kalman filter) and produce an estimate that allows the spacecraft to remain oriented correctly.

## Features

### Quaternion Mathematics


