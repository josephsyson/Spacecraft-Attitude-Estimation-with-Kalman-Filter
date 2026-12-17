# Spacecraft Attitude Estimation with Kalman Filter
Built for the ASEN 1030 final project at CU Boulder. The course required the slides and reflection; I published the code and write-up here on my own to share the work publicly.

## Summary

A MATLAB simulation that estimates a spacecraft's orientation by combining two imperfect sensors, a star tracker and gyroscope, with an error-state Kalman filter. Neither sensor alone can be used for a good long-term estimate: the star tracker is noisy but drift-free, and the gyroscope is smooth but its bias accumulates into unbounded drift. The filter combines the measurements from both sensors and outputs a much more accurate estimate of true spacecraft attitude.

## Importance

Spacecraft and satellites need to know their orientation at all times: solar panels must face the Sun, and instruments must stay pointed towards their targets. Real attitude determination systems pair an absolute attitude sensor (such as a star tracker) with an inertial sensor (such as a gyroscope), and use a state estimator like a Kalman filter to combine them into an estimate more accurate than either sensor alone.

## How It Works

### Attitude Representation (Quaternions):
Instead of using Euler angles which run the risk of losing a degree of freedom when two axes of rotation become parallel, unit quaternions will always represent an accurate rotation as they represent a magnitude of rotation around an arbitrary 3D axis. Attitude is propagated using quaternion multiplication which must be normalized to represent a valid rotation (hence a unit quaternion). Other quaternion aspects in the simulation include finding the difference between two rotational positions using the conjugate of the quaternion as well as transforming a quaternion into a rotation matrix for plotting.

### Simulation Specifications (User Specified):
The first prompt is to specify the duration of the simulation which ranges from 0.5 to 720 hours which allows the Kalman filter enough time to converge onto an accurate estimate while limiting it to the assumption that the gyroscope would be recalibrated after a month. 
- True Motion: The user can ch





