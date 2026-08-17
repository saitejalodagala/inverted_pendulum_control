%% =========================================================================
% CONTROLLER_LQG.M
% Linear Quadratic Gaussian (LQG) & Kalman Filter State Estimator
% Inverted Pendulum on a Cart Control Project
% =========================================================================

function [L, K, N_bar, kalman_sys] = controller_lqg(A, B, C, D, p)
    if nargin < 5
        p = parameters();
    end
    if nargin < 4
        [~, A, B, C, D] = linear_model(p);
    end

    % --- 1. Compute LQR Gain K and Precompensator N_bar ---
    [K, N_bar] = controller_lqr(A, B, C, D, p);

    % --- 2. Define Process Disturbance & Sensor Noise Covariances ---
    % Process disturbance entering through actuator/plant
    Gw = B; % Disturbance enters through force channel
    
    W = p.var_w;                    % Process noise covariance
    V = diag([p.var_x, p.var_theta]); % Measurement noise covariance for [x; theta]

    % --- 3. Compute Kalman Filter Estimator Gain L (Algebraic Riccati for Filter) ---
    % Error dynamics: e_dot = (A - L*C)*e
    % L is calculated to minimize steady-state state estimation error covariance P_e
    [L, P_e, observer_poles] = lqe(A, Gw, C, W, V);

    % Construct State-Space Estimator Model
    % Input to Estimator: [u; y_measured] -> Output: x_hat
    A_est = A - L * C;
    B_est = [B, L];
    C_est = eye(4);
    D_est = zeros(4, 3);
    kalman_sys = ss(A_est, B_est, C_est, D_est);
    kalman_sys.StateName  = {'x_hat', 'x_dot_hat', 'theta_hat', 'theta_dot_hat'};
    kalman_sys.InputName  = {'u', 'y_x_meas', 'y_th_meas'};
    kalman_sys.OutputName = {'x_est', 'x_dot_est', 'theta_est', 'theta_dot_est'};

    % --- 4. Display LQG / Kalman Filter Results ---
    fprintf('====================================================\n');
    fprintf('           KALMAN FILTER / LQG DESIGN SUMMARY       \n');
    fprintf('====================================================\n');
    fprintf('Process Noise Covariance W:       %8.4e\n', W);
    fprintf('Measurement Noise Covariance V:   diag([%8.4e, %8.4e])\n\n', V(1,1), V(2,2));
    
    fprintf('Kalman Filter Gain Matrix L (4x2):\n');
    fprintf('  State        | Gain for x_meas | Gain for theta_meas\n');
    fprintf('  -------------+-----------------+--------------------\n');
    fprintf('  x_hat        | %+15.4f | %+19.4f\n', L(1,1), L(1,2));
    fprintf('  x_dot_hat    | %+15.4f | %+19.4f\n', L(2,1), L(2,2));
    fprintf('  theta_hat    | %+15.4f | %+19.4f\n', L(3,1), L(3,2));
    fprintf('  theta_dot_hat| %+15.4f | %+19.4f\n', L(4,1), L(4,2));
    
    fprintf('\nObserver Poles (eig(A - L*C)):\n');
    for k = 1:length(observer_poles)
        fprintf('  lambda_obs_%d = %+8.4f %+8.4fi\n', ...
            k, real(observer_poles(k)), imag(observer_poles(k)));
    end
    fprintf('====================================================\n\n');
end
