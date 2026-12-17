# Spacecraft Attitude Estimation with Kalman Filter
Built for the ASEN 1030 final project at CU Boulder. The course required the slides and reflection; I published the code and write-up here on my own to share the work publicly.

## Summary

A MATLAB simulation that estimates a spacecraft's orientation by combining two imperfect sensors, a star tracker and gyroscope, with an error-state Kalman filter. Neither sensor alone can be used for a good long-term estimate: the star tracker is noisy but drift-free, and the gyroscope is smooth but its bias accumulates into unbounded drift. The filter combines the measurements from both sensors and outputs a much more accurate estimate of true spacecraft attitude.

## Importance

Spacecraft and satellites need to know their orientation at all times: solar panels must face the Sun, and instruments must stay pointed towards their targets. Real attitude determination systems pair an absolute attitude sensor (such as a star tracker) with an inertial sensor (such as a gyroscope), and use a state estimator like a Kalman filter to combine them into an estimate more accurate than either sensor alone.

## How It Works

### - Attitude Representation (Quaternions):



