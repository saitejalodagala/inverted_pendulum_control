%% =========================================================================
% CONTROLLER_LQR.M
% Linear Quadratic Regulator (LQR) Synthesis with Feedforward Precompensation
% Inverted Pendulum on a Cart Control Project
% =========================================================================

function [K, N_bar, Q, R, closed_loop_poles] = controller_lqr(A, B, C, D, p)
    if nargin < 5
        p = parameters();
    end
    if nargin < 4
        [~, A, B, C, D] = linear_model(p);
    end

    % --- 1. State and Input Weighting Matrices (Bryson's Rule Tuning) ---
    % State vector: x = [x, x_dot, theta, theta_dot]'
    % Penalties:
    %   x:         cart position error
    %   x_dot:     cart velocity
    %   theta:     pendulum tilt angle (high penalty to keep upright)
    %   theta_dot: pendulum angular velocity
    
    q_x         = 25.0;   % Weight on cart position error
    q_x_dot     = 2.0;    % Weight on cart velocity
    q_theta     = 150.0;  % Heavy penalty on pendulum tilt
    q_theta_dot = 10.0;   % Penalty on pendulum angular velocity
    
    Q = diag([q_x, q_x_dot, q_theta, q_theta_dot]);
    
    % Control Effort Penalty (R)
    R = 0.1;

    % --- 2. Solve Algebraic Riccati Equation for Optimal Gain K ---
    % J = integral( x'*Q*x + u'*R*u ) dt
    % u = -K * x
    [K, S, closed_loop_poles] = lqr(A, B, Q, R);

    % --- 3. Compute Feedforward Precompensator Gain N_bar for Reference Tracking ---
    % We want steady state cart position x_ss = x_ref
    % [A  B ] [Nx] = [0]
    % [Cx 0 ] [Nu]   [1]
    Cx = [1, 0, 0, 0]; % Measure cart position state
    
    M_mat = [A, B;
             Cx, 0];
    target_vec = [0; 0; 0; 0; 1];
    
    N_solution = M_mat \ target_vec;
    Nx = N_solution(1:4);
    Nu = N_solution(5);
    
    N_bar = Nu + K * Nx;

    % --- 4. Display LQR Design Results ---
    fprintf('====================================================\n');
    fprintf('            LQR CONTROLLER DESIGN SUMMARY           \n');
    fprintf('====================================================\n');
    fprintf('State Weighting Matrix Q:\n');
    disp(Q);
    fprintf('Control Weighting R: %8.4f\n\n', R);
    fprintf('Optimal State Feedback Gain Vector K (1x4):\n');
    fprintf('  K_x     = %+10.4f\n', K(1));
    fprintf('  K_x_dot = %+10.4f\n', K(2));
    fprintf('  K_th    = %+10.4f\n', K(3));
    fprintf('  K_th_dot= %+10.4f\n', K(4));
    fprintf('\nFeedforward Precompensator Gain N_bar = %+10.4f\n\n', N_bar);
    
    fprintf('Closed-Loop Poles (eig(A - B*K)):\n');
    for k = 1:length(closed_loop_poles)
        fprintf('  lambda_cl_%d = %+8.4f %+8.4fi (Damping: %.3f, Freq: %.2f rad/s)\n', ...
            k, real(closed_loop_poles(k)), imag(closed_loop_poles(k)), ...
            -real(closed_loop_poles(k))/abs(closed_loop_poles(k)), abs(closed_loop_poles(k)));
    end
    fprintf('====================================================\n\n');
end
