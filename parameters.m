%% =========================================================================
% PARAMETERS.M
% Physical System Parameters, Initial Conditions, and Simulation Config
% Inverted Pendulum on a Cart Control Project
% =========================================================================

function p = parameters()
    % --- Physical Plant Constants ---
    p.M = 1.0;       % Mass of the cart (kg)
    p.m = 0.2;       % Mass of the pendulum (kg)
    p.l = 0.3;       % Length to pendulum center of mass (m) (Total length = 2*l = 0.6m)
    p.I = 0.006;     % Pendulum moment of inertia about COM (kg*m^2) [I = (1/3)*m*l^2 = 0.006]
    p.b = 0.1;       % Cart viscous friction coefficient (N*s/m)
    p.c = 0.005;     % Pendulum rotational joint damping (N*m*s/rad)
    p.g = 9.81;      % Gravitational acceleration (m/s^2)

    % Auxiliary combined inertia denominator
    p.denom = p.I * (p.M + p.m) + p.M * p.m * p.l^2;

    % --- Actuator Limits ---
    p.u_max = 25.0;  % Maximum control force (N)
    p.u_min = -25.0; % Minimum control force (N)

    % --- Initial Conditions [x (m), x_dot (m/s), theta (rad), theta_dot (rad/s)] ---
    p.x0 = [0.0;     % Initial cart position (m)
            0.0;     % Initial cart velocity (m/s)
            0.15;    % Initial pendulum angle perturbation (~8.6 degrees)
            0.0];    % Initial pendulum angular velocity (rad/s)

    % --- Target Reference ---
    p.x_ref = 1.0;   % Step reference for cart position (1.0 meter)

    % --- Disturbance Settings ---
    p.dist_time = 4.0;     % Time when external impulse force occurs (s)
    p.dist_duration = 0.1; % Disturbance pulse duration (s)
    p.dist_force = 12.0;   % Disturbance force magnitude (N)

    % --- Sensor Noise Covariance (for Kalman Filter / LQG) ---
    p.var_x = 1e-4;        % Variance of cart position sensor (m^2)
    p.var_theta = 1e-4;    % Variance of angle sensor (rad^2)
    p.var_w = 0.05;        % Process disturbance covariance (N^2)

    % --- Simulation Time Settings ---
    p.t_start = 0.0;
    p.t_end = 8.0;
    p.dt = 0.005;          % Time step for fixed-step / animation (s)
    p.t_span = p.t_start:p.dt:p.t_end;
end
