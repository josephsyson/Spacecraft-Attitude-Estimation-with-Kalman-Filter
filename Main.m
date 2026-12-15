%% Sensor Error (degrees per second)
Tracker_Angle_Noise = 3/3600; % CT-601 Star Tracker has a 3 arcsec angular accuracy
Gyro_Noise = 1e-7*(180/pi); % Noise for a good gyro is approximately 1e-7 rad/sec
Gyro_Drift = 0.5/3600; % The average drift for a gyro is 0.5 deg/hr
Gyro_RW = 1e-10*(180/pi); % How the bias drifts over time
sample_time = 8; % 8 Seconds between every sample based on

%% Simulation Specs (Users Choice)
sim_length = input("Enter Simulation Length (s): ");
dt = 1;
time = 0:dt:sim_length;
N = length(time);

%% Simulated Data Containing Error
% Creates a 1 by N matrix for each of the required values
True_Angle = 10 * sin(2*pi*time / 5400);
True_Rate = [0, diff(True_Angle)/dt];
Gyro_Bias = Gyro_Drift + cumsum(Gyro_RW * randn(1, N) * sqrt(dt)); % Gyro bias accumulates but normal standard deviation is proportional to the growth of time
Tracker_Measurements = True_Angle + (Tracker_Angle_Noise * randn(1, N)); % Calculates the Star Tracker Bias
Gyro_Measurements = True_Rate + Gyro_Bias + (Gyro_Noise * randn(1, N)); % Combines gyro bias and gyro noise

%% State Matrices
x = [0; 0]; % Initial State [Angle; Bias]
F = [1, -dt; 0, 1]; % Will be multiplied by x to model how the system transitions over 1 second
B = [dt; 0]; % Will be multiplied by gyro reading
H = [1, 0]; % Row vector to extract only the Estimated angle from x

P = [1, 0; 0, Gyro_Drift^2]; % Initial uncertainty state, 1 degree of variance for angle and the bias size
Q = [(Gyro_Noise^2 * dt), 0; 0, (Gyro_RW^2 * dt)]; % Adds uncertainty from the gyro (squared because variance is standard deviation squared which is what is used to quantify sensor noise)
R = (Tracker_Angle_Noise^2); % Adds uncertainty for the star tracker

%% Kalman Filter Loop
Estimated_Angle = zeros(1, N);
Estimated_Bias = zeros(1, N);

for k = 2:N
    u = Gyro_Measurements(k);
    x = (F * x) + (B * u); % The state extrapolation equation
    P = (F * P * F') + Q; % The predicted variance

    if mod(time(k) , sample_time) == 0 % When the Star Tracker Updates based on the 8 second sample time
        z = Tracker_Measurements(k); % Introduces the Star Tracker Measurement
        K = (P * H' * ((H * P * H') + R)^-1); % Kalman Gain
        x = x + (K * (z - (H * x))); % Update Position
        P = (eye(2) - (K * H)) * P ; % Update Variance

    end
    Estimated_Angle(k) = x(1);
    Estimated_Bias(k) = x(2);
end

Gyro_Only = [0, cumsum(Gyro_Measurements(2:end)) * dt];
err_gyro = (Gyro_Only - True_Angle) * 3600;         % arcsec
err_kf   = (Estimated_Angle - True_Angle) * 3600;   % arcsec

figure;
plot(time/60, err_gyro, 'r', 'LineWidth', 1.5); hold on;
plot(time/60, err_kf, 'b', 'LineWidth', 1.5);
legend("Gyro only", "Kalman filter");
xlabel("Time (min)"); ylabel("Angle error (arcsec)");
title("Attitude Error: Gyro Only vs. Kalman Filter");
grid on;


Tracker_IDX = 1:sample_time:N;
figure;
subplot(2,1,1);
plot(time, True_Angle, 'w-', 'LineWidth', 1.5); hold on;
plot(time(Tracker_IDX), Tracker_Measurements(Tracker_IDX), 'ro', 'MarkerSize', 4);
plot(time, Estimated_Angle, 'b-', 'LineWidth', 1.5);
legend("True Angle", "Tracker Samples (8s)", "Kalman Estimate");
xlabel("Time (s)"); ylabel("Angle (deg)");
title("Attitude Estimation");
grid on;

subplot(2,1,2);
plot(time, Gyro_Bias * 3600, 'w--', 'LineWidth', 1.5); hold on;
plot(time, Estimated_Bias * 3600, 'g-', 'LineWidth', 1.5);
legend("True Gyro Bias", "Estimated Bias");
xlabel("Time (s)"); ylabel("Bias (deg/hr)");
title("Gyro Bias Estimation");
grid on;