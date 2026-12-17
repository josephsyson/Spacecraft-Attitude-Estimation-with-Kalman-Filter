%% ---INTRODUCTION---
% The following script is an attitude simulator for an object using an
% absolute attitude sensor and an inertial sensor. For the default
% settings, a CT-601 Star Tracker with specs cited from Ball Aerospace and
% a DRIRU-II gyroscope with error measurements cited from Joseph Sedlak.
% The user can select between default sensors or enter their own custom
% values alongside custom initial position of the object and its rotational
% velocity. Using a Kalman Filter, the user can choose the filter's initial
% knowledge of the object's motion and observe how quickly the filter can
% cut out the noise from the two sensors. The output of the script is three
% plots: the error from the gyroscope vs. error after Kalman Filter, The
% Kalman Filter's prediction of the gyroscope bias over time, and lastly a
% 3D model of the true motion compared to the estimate from the sensors and the
% Kalman Filter. 
%

%% Set Up
Max_Hours = 720; % The Sedlak Paper states that gyro noise info holds for up to 1 month
Sim_Time = input("Enter Simulation Length in Hours (0.5 to 720):\n ");
while isempty(Sim_Time) || Sim_Time < 0.5 || Sim_Time > Max_Hours || ~isscalar(Sim_Time)
    Sim_Time = input("Invalid Simulation Length. Enter Value Between 0.5 and 720 Hours: \n");
end
dt = 1;
time = 0:dt:Sim_Time*3600;
N = numel(time);

%% Sensor Error (radians per second)
fprintf("\nSensor Options: \n");
fprintf(" 1) Default: CT-601 Star Tracker (3 arcsec noise and 8 seconds between samples), DRIRU-II-Class Gyro (0.0206 arcsec/s^.5 noise,.5 arcsec/s initial bias, and 2.06e-5 arcsec/s^1.5 Random Walk)\n")
fprintf(" 2) Custom Values\n")
Sensor_Choice = User_Choice("Sensor Selection: ", 1, 2);
if Sensor_Choice == 1
    Tracker_Angle_Noise = deg2rad(3/3600); % CT-601 Star Tracker has a 3 arcsec angular accuracy
    Gyro_Noise = 1e-7; % Noise for a good gyro is approximately 1e-7 rad/sec
    Gyro_Bias0 = deg2rad(0.5/3600)*ones(3,1); % Initial gyro bias
    Gyro_RW = 1e-10; % How the bias drifts over time (Random Walk)
    sample_time = 8;% 8 Seconds between every sample 

else
    Tracker_Angle_Noise = input("Enter star tracker noise (arcsec): ") * pi/(180*3600);
    Gyro_Noise = input("Enter gyro noise (arcsec/s^.5): ") * pi/(180*3600);
    Gyro_Bias0 = input("Enter initial gyro bias vector [x; y; z] (arcsec/s): ");
    while ~isnumeric(Gyro_Bias0) || numel(Gyro_Bias0) ~= 3
        Gyro_Bias0 = input("Invalid gyro bias. Enter three values [x; y; z]: ");
    end
    Gyro_Bias0 = Gyro_Bias0(:) * pi/(180*3600);
    Gyro_RW = input("Enter gyro bias random walk (arcsec/s^1.5): ") * pi/(180*3600);
    sample_time = input("Enter star tracker sample interval (seconds): ");
end


%% True Motion of the Object
% Rotation Rate about each axis
fprintf("\nSelect choice for Angular Velocity of the Object: \n")
fprintf(" 1) Custom Values\n")
fprintf(" 2) Random Values\n")
Motion_Choice = User_Choice("Motion Selection: ", 1, 2);
if Motion_Choice == 1 
    w0 = input("Enter angular velocity vector [x; y; z] (rad/s): ");
    while ~isnumeric(w0) || numel(w0) ~= 3
        w0 = input("Invalid angular velocity. Enter three values [x; y; z]: ");
    end
else
    w0 = 1e-3 * randn(3, 1);
end
w_true = repmat(w0(:), 1, N); % Repeats the angular velocity for all N because it's assumed to stay constant

q_true = zeros(4, N); 
fprintf("\nSelect Choice for Initial Position of the Object in Quaternion form: \n")
fprintf(" 1) Default: [1, 0, 0, 0]\n")
fprintf(" 2) Random Values\n")
fprintf(" 3) Custom Values\n")
Position_Choice = User_Choice("Position Selection: ", 1, 3);
if Position_Choice == 1 % Sets it as default
    q0 = [1; 0; 0; 0];
elseif Position_Choice == 2 % Sets it as a random quaternion but normalizes it to unit length
    q0 = randn(4,1);
else % Allows for the user to select their desired starting position and normalizes it
    q0 = input("Enter initial quaternion [w; x; y; z]: ");
    while ~isnumeric(q0) || numel(q0) ~= 4 || norm(q0) == 0 
        q0 = input("Invalid quaternion. Enter four values [w; x; y; z]: ");
    end
end
q_true(:,1) = q0(:) / norm(q0);

for k = 2:N % Propagates the true motion of the box
    q_true(:,k) = propagate_quat(q_true(:,k-1), w_true(:, k-1), dt);
end

%% Simulated Sensors
Gyro_Bias = Gyro_Bias0 + cumsum(Gyro_RW * randn(3, N) * sqrt(dt), 2); % Gyro bias accumulates but normal standard deviation is proportional to the growth of time
Gyro_Measurements = w_true + Gyro_Bias + (Gyro_Noise * randn(3, N)); % Combines gyro bias and gyro noise

Tracker_Measurements = nan(4, N); % Only records angle measurements for when the star tracker updates
for k = 1:N
    if mod(time(k), sample_time) == 0
        Small_Rot = propagate_quat([1; 0; 0; 0], Tracker_Angle_Noise * randn(3, 1), 1); % Adds a small random rotation
        Tracker_Measurements(:, k) = quat_mult(q_true(:,k), Small_Rot); 
    end
end
q_gyro = zeros(4, N);
q_gyro(:,1) = q_true(:,1);

for k = 2:N
    q_gyro(:,k) = propagate_quat(q_gyro(:,k-1), Gyro_Measurements(:,k), dt); % Propagate the rotation of the box in quaternion form
end

err_gyro = zeros(1, N);
for k = 1:N
    err_gyro(k) = Attitude_Error(q_true(:,k), q_gyro(:, k)) * (180/pi) * 3600; % Calculates the error from the gyro in arcsec
end

%% 3D Kalman Filter
q_hat = zeros(4, N); % The filters predicted quaternion
b_hat = zeros(3, N); % The filters predicted Bias
b_hat(:,1) = [0; 0; 0]; % The filter starts knowing nothing about the bias
fprintf("\nSelect the Kalman Filter's knowledge of the Object's Starting " + ...
    "Position\n")
fprintf(" 1) Starts Knowing the Initial Position of the Object\n")
fprintf(" 2) Starts with Random Error (up to 180 deg)\n")
Initial_KF_Position = User_Choice("Select KF initial knowledge: ", 1, 2);
if Initial_KF_Position == 1
    q_hat(:,1) = q_true(:,1);
else
    KFerror0 = randn(3, 1); % Small random error of direction
    KFerror0 = KFerror0 / norm(KFerror0); % Normalizes it
    q_hat(:,1) = quat_mult(q_true(:,1), propagate_quat([1;0;0;0], ...
        deg2rad(180*rand()).*KFerror0, 1)); % Rotates by random number of 
    % degrees (up to 180)

end

% --Initial Uncertainty States-- (squared because variance is standard 
% deviation squared):

P = blkdiag(deg2rad(1)^2*eye(3), deg2rad(1/3600)^2*eye(3)) ;
% Initial uncertainty state, 6x6 matrix with uncertainties along each axis
% along the diag. The first three are predicting the initial orientation is
% off by about 1 degree in each direction while the last three predict the
% gyro bias to be around 1 arcsec/s which is optimistic so the first update
% is a large correction

Q = blkdiag((Gyro_Noise^2*dt)*eye(3), (Gyro_RW^2*dt)*eye(3));
% Process Noise covariance matrix (uncertainty that builds over time): Adds 
% uncertainty for the gyro as time increases

V = (Tracker_Angle_Noise^2) * eye(3);
% Measurement Noise Covariance matrix (Random error in an external snapshot): 
% Adds uncertainty for the star tracker (constant)

for k = 2:N % Loop from the second value to N
    % -- Prediction Step -- 
    w_hat = Gyro_Measurements(:,k) - b_hat(:, k-1); % The estimate of the 
    % rotation rate without the bias
    q_hat(:,k) = propagate_quat(q_hat(:, k-1), w_hat, dt); % Update 
    % quaternion for each dt
    b_hat(:, k) = b_hat(:,k-1); % Updates bias for each dt
    
    V_step = quat_to_rot(propagate_quat([1;0;0;0], w_hat, dt));
    % The rotation matrix for the rotation the filter applied this step
    
    F_x = [V_step', -eye(3)*dt;
        zeros(3), eye(3)]; 
    % Reduces Sola's 18x18 transition matrix to a 6x6 because only a star
    % tracker and gyro are used (Sola 270), it described how an error in
    % the state evolves over one time step. The Top left rotates the
    % attitude error along with the object, the top right accounts for the
    % gyro bias error within the attitude over dt, bottom left shows
    % attitude error does not change the bias, and the bottom right shows
    % bias error stays constant between updates.
    
    P = F_x * P * F_x' + Q;
    % Updates how certain the filter is on the prediction (Sola 269). This
    % simpler form is used for the gyroscope as the uncertainty grows due
    % to growing bias. It propagates the filter's uncertainty through F_x
    % and adds gyro noise (Q)


    % -- Update Step (updates for every star tracker reading)-- 
    if ~isnan(Tracker_Measurements(1, k))
        q_measured = Tracker_Measurements(:,k); % The reading from the star 
        % tracker
        q_error = quat_mult([q_hat(1,k); -q_hat(2:4, k)], q_measured); 
        % Find the difference between the predicted angle and the star tracker 
        % angle using the conjugate definition of quaternion
        
        if q_error(1) < 0
            q_error = -q_error;
        end
        z_error = 2 * q_error(2:4);
        % Checks that q_error took the shortest path between the two and
        % converts it to a 3D error angle vector. This substitutes (y-h(x))
        % in equation 275

        H = [eye(3), zeros(3)]; 
        % Used to pull out only the error angle vector to calculate K
        
        K = (P * H') / ((H * P * H') + V); 
        % (Sola 274) Essentially (Uncertainty Gyro / Uncertainty Gyro +
        % Star Tracker Noise) so it gauges how much to trust the star
        % tracker vs gyro

        dx = K*z_error; % Updates the observed error correction
        
        q_hat(:,k) = propagate_quat(q_hat(:,k), dx(1:3), 1);
        % Propagates by the error correction for angle

        b_hat(:,k) = b_hat(:,k) + dx(4:6);
        % Adds to correct the bias

        P = (eye(6) - (K * H)) * P * (eye(6) - (K * H))' + (K * V * K');
        % The symmetric and positive Joseph form recommended by Sola in
        % footnote 26. A more numerically stable form of the covariance
        % update. This form is used because the star tracker provides a
        % much more confident update of the orientation.
    end
end

kf_error = zeros(1, N);
for k = 1:N
    kf_error(k) = Attitude_Error(q_true(:,k), q_hat(:,k)) * (180/pi) * 3600;
end
% Calculates the error between the true motion and the Kalman Filter
% predicted at each step

%% Results Summary
settle_time = min(50 * sample_time, 0.5 * time(end)); % Assume the simulation has reached steady state after 50 updates or half the simulation time
steady = time >= settle_time; % Steady state 
fprintf("\n---- SIMULATION SPECS ----\n");
fprintf("Duration: %.1f hours | Time step: %.1f s | Tracker interval: %.1f s\n", ...
Sim_Time, dt, sample_time);
fprintf("Tracker noise: %.2f arcsec | Gyro noise: %.3g arcsec/s^0.5 | Gyro RW: %.3g arcsec/s^1.5\n", ...
Tracker_Angle_Noise*(180/pi)*3600, Gyro_Noise*(180/pi)*3600, Gyro_RW*(180/pi)*3600);
fprintf("Initial gyro bias: [%.3g %.3g %.3g] arcsec/s\n", Gyro_Bias0*(180/pi)*3600);
fprintf("Angular velocity: [%.3g %.3g %.3g] rad/s\n", w0(:));
fprintf("True initial quaternion [w x y z]: [%.3g %.3g %.3g %.3g]\n", q_true(:,1));
fprintf("Kalman initial attitude error: %.2f deg\n", ...
rad2deg(Attitude_Error(q_true(:,1), q_hat(:,1))));
fprintf("Settle time skipped for averages: %.0f s\n", settle_time);

fprintf("\n ---- RESULTS (%.1f hour simulation) ----\n", Sim_Time);
fprintf("Final Error:   Gyro %.1f arcsec | Kalman %.1f arcsec\n", err_gyro(end), kf_error(end));
fprintf("Steady State Average Error: Gyro %.1f arcsec | Kalman %.1f arcsec\n", mean(err_gyro(steady)), mean(kf_error(steady)));
fprintf("Worst-case (steady state): Gyro %.1f arcsec | Kalman %.1f arcsec\n", ...
    max(err_gyro(steady)), max(kf_error(steady)));
fprintf("Final gyro bias estimate error: %.2e arcsec/s\n", ...
    (180/pi)*3600 * norm(b_hat(:,end) - Gyro_Bias(:,end)));
fprintf("Improvement: Kalman is %.3gx more accurate than gyro-only (steady state)\n", ...
    mean(err_gyro(steady)) / mean(kf_error(steady)));

%% Error Plots
figure;
plot(time/60, err_gyro, 'r', 'LineWidth', 1.5); 
hold on;
plot(time/60, kf_error, 'b', 'LineWidth', 1.5);
legend("Gyro Only", "Kalman Filter")
xlabel("Time (min)"); 
ylabel("Attitude error (arcsec)");
title("3D Attitude Error");
grid on;

figure;
plot(time/60, (180/pi)*3600*b_hat', 'LineWidth', 1.2); 
hold on;
yline((180/pi)*3600*Gyro_Bias0, 'w--');
legend(["Estimated X", "Estimated Y", "Estimated Z", "True Initial Bias"])
xlabel("Time (min)"); ylabel("Estimated gyro bias (deg/hr)");
title("Gyro Bias Estimate"); grid on;

%% True Box Motion and Plot
corners = 0.5*[
    -2, -1, -1; % Corner 1
    -2, 1, -1; % Corner 2
    -2, -1, 1; % Corner 3
    -2, 1, 1; % Corner 4
    2, -1, -1; % Corner 5
    2, 1, -1; % Corner 6
    2, -1, 1; % Corner 7
    2, 1, 1]; % Corner 8

faces = [
    1, 2, 4, 3; % Side 1
    5, 6, 8, 7; % Side 2
    1, 2, 6, 5; % Side 3
    3, 4, 8, 7; % Side 4
    1, 3, 7, 5; % Side 5
    2, 4, 8, 6]; % Side 6

figure; 
hold on;
h_true = patch('Vertices', corners, 'Faces', faces, 'FaceColor', [0.6 0.7 1]);
axis equal; axis([-3 3 -3 3 -3 3]); grid on; view(3);
xlabel("X"); ylabel("Y"); zlabel("Z"); title("Spacecraft Attitude");
h_gyro = patch('Vertices', corners, 'Faces', faces, 'FaceColor', 'none', 'EdgeColor', 'r', 'LineWidth', 1.5);
h_kf = patch('Vertices', corners, 'Faces', faces, 'FaceColor', 'none', 'EdgeColor', 'b', 'LineWidth', 1.5);
legend("True Motion", "Sensor Estimation", "Kalman Filter Estimation")


out_dir = fullfile(pwd, 'images');
if ~isfolder(out_dir), mkdir(out_dir); end
gif_file = fullfile(out_dir, 'attitude_animation.gif');
gif_step = max(30, floor(numel(time)/150));  % aim for roughly 150 frames
first_frame = true;

for k = 1:gif_step:numel(time)
    h_true.Vertices = (quat_to_rot(q_true(:,k)) * corners')';
    h_gyro.Vertices = (quat_to_rot(q_gyro(:,k)) * corners')';
    h_kf.Vertices   = (quat_to_rot(q_hat(:,k))  * corners')';
    drawnow

    [img, map] = rgb2ind(frame2im(getframe(gcf)), 256);
    if first_frame
        imwrite(img, map, gif_file, 'gif', 'LoopCount', inf, 'DelayTime', 0.05);
        first_frame = false;
    else
        imwrite(img, map, gif_file, 'gif', 'WriteMode', 'append', 'DelayTime', 0.05);
    end
end



%% Helper Functions
function q_new = propagate_quat(q, w, dt)
    theta = norm(w) * dt; % norm of the angle is the spin speed times time 
    % gives the distance
    if theta < 1e-12
        dq = [1;0;0;0]; % Sets no rotation to avoid dividing by zero
    else
        axis_direction = w / norm(w); % unit vector for the axis of rotation
        dq = [cos(theta/2); axis_direction * sin(theta/2)]; % The rotation 
        % that occurs in this step defined by the definition of quaternion
    end
    q_new = quat_mult(q, dq); % Rotates the object by the rotation which 
    % occurred during the time step
    q_new = q_new / norm(q_new); % Normalizes it to have a length of 1
end

function r = quat_mult(a, b) % Quaternion multiplication 
    r = [a(1)*b(1) - a(2)*b(2) - a(3)*b(3) - a(4)*b(4);
    a(1)*b(2) + a(2)*b(1) + a(3)*b(4) - a(4)*b(3);
    a(1)*b(3) - a(2)*b(4) + a(3)*b(1) + a(4)*b(2);
    a(1)*b(4) + a(2)*b(3) - a(3)*b(2) + a(4)*b(1)];
end

function R = quat_to_rot(q) % The quaternion to rotation matrix formula 
% required by MATLAB to plot the rotation
    w = q(1); x = q(2); y = q(3); z = q(4); % Separate each part of the 
    % quaternion
    R = [1-2*(y^2+z^2), 2*((x*y)-(w*z)), 2*((x*z)+(w*y));
        2*((x*y)+(w*z)), 1-2*(x^2+z^2), 2*((y*z)-(w*x));
        2*((x*z)-(w*y)), 2*((y*z)+(w*x)), 1-2*(x^2+y^2)];
end

function e = Attitude_Error(qa, qb) % Calculates the angle between the two 
% orientations
    dq = quat_mult(qb, [qa(1); -qa(2:4)]); % Quaternion multiplication 
    % between one and the conjugate of the other
    e = 2*atan2(norm(dq(2:4)), abs(dq(1))); % Extracts the shortest angle 
    % between the quaternions in radians 
end

function choice = User_Choice(prompt, min, max) % Function to help guide the
% selection choices of the simulation
choice = input(prompt);
while isempty(choice) || ~isscalar(choice) || choice < min || choice > max || choice ~= fix(choice)
    choice = input(sprintf("Invalid choice. Enter an integer between %d and %d: ", min, max));
end
end

