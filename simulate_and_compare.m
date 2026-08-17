%% =========================================================================
% SIMULATE_AND_COMPARE.M
% Comprehensive Simulation, Disturbance Rejection, and Performance Benchmarking
% Inverted Pendulum on a Cart Control Project
% =========================================================================

function [metrics_table, sim_data] = simulate_and_compare()
    close all; clc;
    fprintf('=================================================================\n');
    fprintf('   INVERTED PENDULUM ON CART: CONTROL BENCHMARK SIMULATION       \n');
    fprintf('=================================================================\n\n');

    % Load parameters and linear model
    p = parameters();
    [sys_ss, A, B, C, D] = linear_model(p);

    % Design Controllers
    % 1. PID Parameters (State-Space PID with Integral Action)
    pid_params.Kp_x  = 16.0;
    pid_params.Kd_x  = 17.5;
    pid_params.Ki_x  = 0.5;
    pid_params.Kp_th = 98.5;
    pid_params.Kd_th = 20.2;
    pid_params.u_min = p.u_min;
    pid_params.u_max = p.u_max;

    % 2. LQR Synthesis
    [K, N_bar] = controller_lqr(A, B, C, D, p);

    % 3. LQG / Kalman Filter Synthesis
    [L, ~, ~] = controller_lqg(A, B, C, D, p);

    % Time Vector
    t_vec = p.t_span;
    N_steps = length(t_vec);
    dt = p.dt;

    % Pre-allocate simulation histories
    % States: [x, x_dot, theta, theta_dot]
    
    % --- 1. Open-Loop Simulation (Uncontrolled) ---
    fprintf('Running Open-Loop Simulation...\n');
    x_ol = zeros(N_steps, 4);
    x_ol(1, :) = p.x0';
    for k = 1:N_steps-1
        t_curr = t_vec(k);
        u_curr = 0; % No control force
        % Check if pendulum fallen beyond +/- 90 degrees
        if abs(x_ol(k, 3)) > pi/2
            x_ol(k+1:end, :) = repmat(x_ol(k, :), N_steps - k, 1);
            break;
        end
        % Run nonlinear step
        k1 = nonlinear_dynamics(t_curr, x_ol(k, :)', u_curr, p);
        k2 = nonlinear_dynamics(t_curr + 0.5*dt, x_ol(k, :)' + 0.5*dt*k1, u_curr, p);
        k3 = nonlinear_dynamics(t_curr + 0.5*dt, x_ol(k, :)' + 0.5*dt*k2, u_curr, p);
        k4 = nonlinear_dynamics(t_curr + dt, x_ol(k, :)' + dt*k3, u_curr, p);
        x_ol(k+1, :) = (x_ol(k, :)' + (dt/6)*(k1 + 2*k2 + 2*k3 + k4))';
    end

    % --- 2. PID Simulation ---
    fprintf('Running State-Space PID Simulation...\n');
    x_pid = zeros(N_steps, 4);
    u_pid = zeros(N_steps, 1);
    x_pid(1, :) = p.x0';
    pid_state = struct('int_e_x', 0);

    for k = 1:N_steps-1
        t_curr = t_vec(k);
        
        % Disturbance pulse force
        u_dist = 0;
        if t_curr >= p.dist_time && t_curr <= (p.dist_time + p.dist_duration)
            u_dist = p.dist_force;
        end
        
        % Compute PID control force
        [u_cmd, pid_state] = controller_pid(t_curr, x_pid(k, :)', p.x_ref, pid_params, pid_state, dt);
        u_total = u_cmd + u_dist;
        u_pid(k) = u_cmd;

        % RK4 Step for Nonlinear System
        k1 = nonlinear_dynamics(t_curr, x_pid(k, :)', u_total, p);
        k2 = nonlinear_dynamics(t_curr + 0.5*dt, x_pid(k, :)' + 0.5*dt*k1, u_total, p);
        k3 = nonlinear_dynamics(t_curr + 0.5*dt, x_pid(k, :)' + 0.5*dt*k2, u_total, p);
        k4 = nonlinear_dynamics(t_curr + dt, x_pid(k, :)' + dt*k3, u_total, p);
        x_pid(k+1, :) = (x_pid(k, :)' + (dt/6)*(k1 + 2*k2 + 2*k3 + k4))';
    end
    u_pid(end) = u_pid(end-1);

    % --- 3. LQR Simulation (State Feedback with Precompensator) ---
    fprintf('Running LQR State-Feedback Simulation...\n');
    x_lqr = zeros(N_steps, 4);
    u_lqr = zeros(N_steps, 1);
    x_lqr(1, :) = p.x0';

    for k = 1:N_steps-1
        t_curr = t_vec(k);
        
        % Disturbance pulse
        u_dist = 0;
        if t_curr >= p.dist_time && t_curr <= (p.dist_time + p.dist_duration)
            u_dist = p.dist_force;
        end

        % LQR Control Law: u = -K*x + N_bar*x_ref
        u_cmd = -K * x_lqr(k, :)' + N_bar * p.x_ref;
        u_cmd = max(p.u_min, min(p.u_max, u_cmd));
        u_total = u_cmd + u_dist;
        u_lqr(k) = u_cmd;

        % RK4 Step
        k1 = nonlinear_dynamics(t_curr, x_lqr(k, :)', u_total, p);
        k2 = nonlinear_dynamics(t_curr + 0.5*dt, x_lqr(k, :)' + 0.5*dt*k1, u_total, p);
        k3 = nonlinear_dynamics(t_curr + 0.5*dt, x_lqr(k, :)' + 0.5*dt*k2, u_total, p);
        k4 = nonlinear_dynamics(t_curr + dt, x_lqr(k, :)' + dt*k3, u_total, p);
        x_lqr(k+1, :) = (x_lqr(k, :)' + (dt/6)*(k1 + 2*k2 + 2*k3 + k4))';
    end
    u_lqr(end) = u_lqr(end-1);

    % --- 4. LQG Simulation (Kalman Filter Estimator + Noisy Sensors) ---
    fprintf('Running LQG Simulation with Kalman Filter & Sensor Noise...\n');
    rng(42); % Fixed random seed for repeatability
    x_lqg = zeros(N_steps, 4);
    x_hat = zeros(N_steps, 4); % Estimated states
    y_noisy = zeros(N_steps, 2);
    u_lqg = zeros(N_steps, 1);
    
    x_lqg(1, :) = p.x0';
    x_hat(1, :) = [0, 0, 0, 0]; % Initial guess with zero knowledge

    for k = 1:N_steps-1
        t_curr = t_vec(k);
        
        % Sensor Measurement with Gaussian noise: y = [x; theta] + v
        noise_x  = sqrt(p.var_x) * randn();
        noise_th = sqrt(p.var_theta) * randn();
        y_meas = [x_lqg(k, 1) + noise_x; 
                  x_lqg(k, 3) + noise_th];
        y_noisy(k, :) = y_meas';

        % Disturbance pulse
        u_dist = 0;
        if t_curr >= p.dist_time && t_curr <= (p.dist_time + p.dist_duration)
            u_dist = p.dist_force;
        end

        % LQG Control based on Estimated State: u = -K * x_hat + N_bar * x_ref
        u_cmd = -K * x_hat(k, :)' + N_bar * p.x_ref;
        u_cmd = max(p.u_min, min(p.u_max, u_cmd));
        u_total = u_cmd + u_dist;
        u_lqg(k) = u_cmd;

        % Kalman Filter Estimator Update:
        % x_hat_dot = A*x_hat + B*u + L*(y_meas - C*x_hat)
        y_hat = C * x_hat(k, :)';
        innov = y_meas - y_hat;
        x_hat_dot = A * x_hat(k, :)' + B * u_cmd + L * innov;
        x_hat(k+1, :) = (x_hat(k, :)' + dt * x_hat_dot)';

        % True Plant Nonlinear RK4 Step
        k1 = nonlinear_dynamics(t_curr, x_lqg(k, :)', u_total, p);
        k2 = nonlinear_dynamics(t_curr + 0.5*dt, x_lqg(k, :)' + 0.5*dt*k1, u_total, p);
        k3 = nonlinear_dynamics(t_curr + 0.5*dt, x_lqg(k, :)' + 0.5*dt*k2, u_total, p);
        k4 = nonlinear_dynamics(t_curr + dt, x_lqg(k, :)' + dt*k3, u_total, p);
        x_lqg(k+1, :) = (x_lqg(k, :)' + (dt/6)*(k1 + 2*k2 + 2*k3 + k4))';
    end
    u_lqg(end) = u_lqg(end-1);
    y_noisy(end, :) = [x_lqg(end, 1) + sqrt(p.var_x)*randn(), x_lqg(end, 3) + sqrt(p.var_theta)*randn()];

    % Pack simulation data structure
    sim_data.t       = t_vec;
    sim_data.x_ol    = x_ol;
    sim_data.x_pid   = x_pid;
    sim_data.u_pid   = u_pid;
    sim_data.x_lqr   = x_lqr;
    sim_data.u_lqr   = u_lqr;
    sim_data.x_lqg   = x_lqg;
    sim_data.x_hat   = x_hat;
    sim_data.y_noisy = y_noisy;
    sim_data.u_lqg   = u_lqg;

    % --- 5. Compute Quantitative Metrics ---
    metrics_table = compute_metrics(t_vec, x_pid, u_pid, x_lqr, u_lqr, x_lqg, u_lqg, x_hat, p);

    % --- 6. Plot & Save Figures ---
    plot_comparisons(sim_data, p);
    plot_kalman(sim_data, p);
end

% -------------------------------------------------------------------------
% HELPER: Compute Quantitative Performance Metrics
% -------------------------------------------------------------------------
function tbl = compute_metrics(t, x_pid, u_pid, x_lqr, u_lqr, x_lqg, u_lqg, x_hat, p)
    dt = t(2) - t(1);
    methods = {'State-Space PID', 'Full-State LQR', 'LQG (Kalman Filter)'};
    x_cell  = {x_pid, x_lqr, x_lqg};
    u_cell  = {u_pid, u_lqr, u_lqg};

    ts_vec       = zeros(3, 1);
    os_vec       = zeros(3, 1);
    max_th_vec   = zeros(3, 1);
    energy_vec   = zeros(3, 1);
    ess_vec      = zeros(3, 1);

    for i = 1:3
        x_hist = x_cell{i};
        u_hist = u_cell{i};
        
        % Cart position
        x_pos = x_hist(:, 1);
        theta_deg = rad2deg(abs(x_hist(:, 3)));
        
        % Overshoot
        peak_x = max(x_pos);
        if peak_x > p.x_ref
            os_vec(i) = ((peak_x - p.x_ref) / p.x_ref) * 100;
        else
            os_vec(i) = 0.0;
        end
        
        % Settling Time (5% error band)
        idx_settled = find(abs(x_pos - p.x_ref) > 0.05 * p.x_ref, 1, 'last');
        if isempty(idx_settled) || idx_settled == length(t)
            ts_vec(i) = t(end);
        else
            ts_vec(i) = t(idx_settled);
        end
        
        % Max Angle Deviation
        max_th_vec(i) = max(theta_deg);
        
        % Steady-state Error
        ess_vec(i) = abs(p.x_ref - x_pos(end));
        
        % Control Energy
        energy_vec(i) = sum(u_hist.^2) * dt;
    end

    % Kalman Filter RMS Estimation Error
    rms_err_x     = sqrt(mean((x_lqg(:, 1) - x_hat(:, 1)).^2));
    rms_err_x_dot = sqrt(mean((x_lqg(:, 2) - x_hat(:, 2)).^2));
    rms_err_th    = sqrt(mean((rad2deg(x_lqg(:, 3) - x_hat(:, 3))).^2));
    rms_err_th_dot= sqrt(mean((rad2deg(x_lqg(:, 4) - x_hat(:, 4))).^2));

    fprintf('\n=========================================================================================\n');
    fprintf('                          CONTROLLER PERFORMANCE BENCHMARK                               \n');
    fprintf('=========================================================================================\n');
    fprintf('%-18s | %-12s | %-12s | %-15s | %-12s | %-12s\n', ...
        'Controller', 'Settling (s)', 'Overshoot(%)', 'Max Tilt (deg)', 'SS Error (m)', 'Energy (J)');
    fprintf('-------------------+--------------+--------------+-----------------+--------------+------------\n');
    for i = 1:3
        fprintf('%-18s | %10.2f s | %10.2f %% | %13.2f d | %10.4f m | %10.2f\n', ...
            methods{i}, ts_vec(i), os_vec(i), max_th_vec(i), ess_vec(i), energy_vec(i));
    end
    fprintf('=========================================================================================\n\n');
    
    fprintf('Kalman Filter Estimation Accuracy (RMS Error vs True States):\n');
    fprintf('  Cart Position (x):       %8.5f m\n', rms_err_x);
    fprintf('  Cart Velocity (x_dot):   %8.5f m/s  (reconstructed unmeasured state!)\n', rms_err_x_dot);
    fprintf('  Pendulum Angle (theta):  %8.5f deg\n', rms_err_th);
    fprintf('  Angular Rate (th_dot):   %8.5f deg/s (reconstructed unmeasured state!)\n\n', rms_err_th_dot);

    tbl = table(methods', ts_vec, os_vec, max_th_vec, ess_vec, energy_vec, ...
        'VariableNames', {'Controller', 'SettlingTime_s', 'Overshoot_pct', 'MaxTilt_deg', 'SSError_m', 'Energy_J'});
end

% -------------------------------------------------------------------------
% HELPER: Plot Controller Comparisons
% -------------------------------------------------------------------------
function plot_comparisons(sim, p)
    t = sim.t;
    fig = figure('Name', 'Controller Benchmark Comparison', 'Color', 'w', ...
                 'Position', [80, 50, 950, 750], 'Visible', 'off');

    % Subplot 1: Cart Position Tracking
    subplot(3, 1, 1);
    plot(t, p.x_ref * ones(size(t)), 'k--', 'LineWidth', 1.5, 'DisplayName', 'Target x_{ref} (1.0m)'); hold on;
    plot(t, sim.x_pid(:, 1), 'r-.', 'LineWidth', 1.5, 'DisplayName', 'State-Space PID');
    plot(t, sim.x_lqr(:, 1), 'b-',  'LineWidth', 1.8, 'DisplayName', 'LQR (State Feedback)');
    plot(t, sim.x_lqg(:, 1), 'm-',  'LineWidth', 1.5, 'DisplayName', 'LQG (Kalman Filter)');
    xline(p.dist_time, 'k:', 'LineWidth', 1.2, 'DisplayName', sprintf('Impulse Disturbance (%.0fN)', p.dist_force));
    grid on; box on;
    ylabel('Cart Position x (m)', 'FontSize', 11, 'FontWeight', 'bold');
    title('Inverted Pendulum on Cart: Controller Benchmark Comparison', 'FontSize', 13, 'FontWeight', 'bold');
    legend('Location', 'Southeast', 'FontSize', 10);
    xlim([0, p.t_end]);

    % Subplot 2: Pendulum Angle Stabilization
    subplot(3, 1, 2);
    plot(t, zeros(size(t)), 'k--', 'LineWidth', 1.0, 'HandleVisibility', 'off'); hold on;
    plot(t, rad2deg(sim.x_pid(:, 3)), 'r-.', 'LineWidth', 1.5, 'DisplayName', 'State-Space PID');
    plot(t, rad2deg(sim.x_lqr(:, 3)), 'b-',  'LineWidth', 1.8, 'DisplayName', 'LQR');
    plot(t, rad2deg(sim.x_lqg(:, 3)), 'm-',  'LineWidth', 1.5, 'DisplayName', 'LQG');
    xline(p.dist_time, 'k:', 'LineWidth', 1.2, 'HandleVisibility', 'off');
    grid on; box on;
    ylabel('Angle \theta (deg)', 'FontSize', 11, 'FontWeight', 'bold');
    legend('Location', 'Northeast', 'FontSize', 10);
    xlim([0, p.t_end]);

    % Subplot 3: Actuator Force / Control Effort
    subplot(3, 1, 3);
    plot(t, sim.u_pid, 'r-.', 'LineWidth', 1.5, 'DisplayName', 'PID Control Force'); hold on;
    plot(t, sim.u_lqr, 'b-',  'LineWidth', 1.8, 'DisplayName', 'LQR Control Force');
    plot(t, sim.u_lqg, 'm-',  'LineWidth', 1.5, 'DisplayName', 'LQG Control Force');
    yline(p.u_max, 'k--', 'LineWidth', 1.0, 'DisplayName', 'Saturation Limit');
    yline(p.u_min, 'k--', 'LineWidth', 1.0, 'HandleVisibility', 'off');
    grid on; box on;
    xlabel('Time (seconds)', 'FontSize', 11, 'FontWeight', 'bold');
    ylabel('Control Force u (N)', 'FontSize', 11, 'FontWeight', 'bold');
    legend('Location', 'Northeast', 'FontSize', 10);
    xlim([0, p.t_end]);

    saveas(fig, 'comparison_response.png');
    close(fig);
end

% -------------------------------------------------------------------------
% HELPER: Plot Kalman Filter Estimation Performance
% -------------------------------------------------------------------------
function plot_kalman(sim, p)
    t = sim.t;
    fig = figure('Name', 'Kalman Filter State Estimation', 'Color', 'w', ...
                 'Position', [100, 70, 950, 700], 'Visible', 'off');

    % 1. Cart Position: True vs Noisy vs Estimated
    subplot(2, 2, 1);
    plot(t, sim.y_noisy(:, 1), '.', 'Color', [0.75, 0.75, 0.75], 'MarkerSize', 5, 'DisplayName', 'Noisy Sensor Measurement'); hold on;
    plot(t, sim.x_lqg(:, 1), 'b-', 'LineWidth', 1.8, 'DisplayName', 'True State x(t)');
    plot(t, sim.x_hat(:, 1), 'r--', 'LineWidth', 1.5, 'DisplayName', 'Kalman Estimate \^x(t)');
    grid on; box on;
    ylabel('Cart Position x (m)', 'FontSize', 10, 'FontWeight', 'bold');
    title('Cart Position: Noise Rejection', 'FontSize', 11, 'FontWeight', 'bold');
    legend('Location', 'Southeast', 'FontSize', 9);

    % 2. Cart Velocity: True vs Estimated (Unmeasured state reconstructed!)
    subplot(2, 2, 2);
    plot(t, sim.x_lqg(:, 2), 'b-', 'LineWidth', 1.8, 'DisplayName', 'True Velocity dx/dt'); hold on;
    plot(t, sim.x_hat(:, 2), 'r--', 'LineWidth', 1.5, 'DisplayName', 'Kalman Estimate (Reconstructed)');
    grid on; box on;
    ylabel('Velocity dx/dt (m/s)', 'FontSize', 10, 'FontWeight', 'bold');
    title('Cart Velocity: Unmeasured State Reconstruction', 'FontSize', 11, 'FontWeight', 'bold');
    legend('Location', 'Northeast', 'FontSize', 9);

    % 3. Pendulum Angle: True vs Noisy vs Estimated
    subplot(2, 2, 3);
    plot(t, rad2deg(sim.y_noisy(:, 2)), '.', 'Color', [0.75, 0.75, 0.75], 'MarkerSize', 5, 'DisplayName', 'Noisy Angle Sensor'); hold on;
    plot(t, rad2deg(sim.x_lqg(:, 3)), 'b-', 'LineWidth', 1.8, 'DisplayName', 'True Angle \theta(t)');
    plot(t, rad2deg(sim.x_hat(:, 3)), 'r--', 'LineWidth', 1.5, 'DisplayName', 'Kalman Estimate \^\theta(t)');
    grid on; box on;
    xlabel('Time (s)', 'FontSize', 10, 'FontWeight', 'bold');
    ylabel('Angle \theta (deg)', 'FontSize', 10, 'FontWeight', 'bold');
    title('Pendulum Angle: Noise Filtering', 'FontSize', 11, 'FontWeight', 'bold');
    legend('Location', 'Northeast', 'FontSize', 9);

    % 4. Angular Velocity: True vs Estimated (Unmeasured state reconstructed!)
    subplot(2, 2, 4);
    plot(t, rad2deg(sim.x_lqg(:, 4)), 'b-', 'LineWidth', 1.8, 'DisplayName', 'True Rate d\theta/dt'); hold on;
    plot(t, rad2deg(sim.x_hat(:, 4)), 'r--', 'LineWidth', 1.5, 'DisplayName', 'Kalman Estimate (Reconstructed)');
    grid on; box on;
    xlabel('Time (s)', 'FontSize', 10, 'FontWeight', 'bold');
    ylabel('Angular Rate (deg/s)', 'FontSize', 10, 'FontWeight', 'bold');
    title('Angular Velocity: State Reconstruction', 'FontSize', 11, 'FontWeight', 'bold');
    legend('Location', 'Northeast', 'FontSize', 9);

    saveas(fig, 'kalman_estimation.png');
    close(fig);
end
