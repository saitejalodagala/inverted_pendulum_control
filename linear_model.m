%% =========================================================================
% LINEAR_MODEL.M
% State-Space Derivation, Linearization, and System Analysis
% Inverted Pendulum on a Cart Control Project
% =========================================================================

function [sys_ss, A, B, C, D, G_x, G_theta] = linear_model(p)
    if nargin < 1
        p = parameters();
    end

    % --- Linearized State-Space Matrices around Upright Equilibrium (theta = 0) ---
    % State vector: x_vec = [x; x_dot; theta; theta_dot]
    % Control input: u = force F applied to the cart (N)
    % Outputs: y = [x; theta] (Cart position and pendulum angle)

    M = p.M;
    m = p.m;
    l = p.l;
    I = p.I;
    b = p.b;
    c = p.c;
    g = p.g;
    denom = p.denom; % I*(M+m) + M*m*l^2

    % State Matrix A (4x4)
    A = [0,                          1,                                  0,                            0;
         0, -(I + m*l^2)*b / denom,         -(m^2 * g * l^2) / denom,        (m * l * c) / denom;
         0,                          0,                                  0,                            1;
         0,      (m * l * b) / denom,      (m * g * l * (M + m)) / denom,   -(M + m)*c / denom];

    % Input Matrix B (4x1)
    B = [0;
         (I + m*l^2) / denom;
         0;
         -(m * l) / denom];

    % Output Matrix C (2x4) -> [x; theta]
    C = [1, 0, 0, 0;
         0, 0, 1, 0];

    % Direct Transmission Matrix D (2x1)
    D = [0;
         0];

    % State-space LTI object
    sys_ss = ss(A, B, C, D);
    sys_ss.StateName  = {'Cart Position (x)', 'Cart Velocity (x_dot)', 'Angle (theta)', 'Angular Velocity (theta_dot)'};
    sys_ss.InputName  = {'Cart Force (u)'};
    sys_ss.OutputName = {'Cart Position (x)', 'Angle (theta)'};

    % --- Transfer Functions ---
    sys_tf = tf(sys_ss);
    G_x     = minreal(sys_tf(1)); % X(s) / U(s)
    G_theta = minreal(sys_tf(2)); % Theta(s) / U(s)

    % --- Controllability and Observability Analysis ---
    Ctrb_mat = ctrb(A, B);
    rank_ctrb = rank(Ctrb_mat);

    Obsv_mat = obsv(A, C);
    rank_obsv = rank(Obsv_mat);

    % --- Open-Loop Poles (Eigenvalues of A) ---
    ol_poles = eig(A);

    % --- Display System Characteristics ---
    fprintf('====================================================\n');
    fprintf('         LINEAR SYSTEM ANALYSIS SUMMARY             \n');
    fprintf('====================================================\n');
    fprintf('State Matrix A (4x4):\n');
    disp(A);
    fprintf('Input Matrix B (4x1):\n');
    disp(B);
    fprintf('Output Matrix C (2x4):\n');
    disp(C);
    fprintf('Controllability Matrix Rank: %d / 4 ', rank_ctrb);
    if rank_ctrb == 4
        fprintf('(SYSTEM IS FULLY CONTROLLABLE)\n');
    else
        fprintf('(SYSTEM IS UNCONTROLLABLE!)\n');
    end

    fprintf('Observability Matrix Rank:   %d / 4 ', rank_obsv);
    if rank_obsv == 4
        fprintf('(SYSTEM IS FULLY OBSERVABLE)\n');
    else
        fprintf('(SYSTEM IS UNOBSERVABLE!)\n');
    end

    fprintf('\nOpen-Loop Poles (Eigenvalues):\n');
    for k = 1:length(ol_poles)
        fprintf('  lambda_%d = %+8.4f %+8.4fi\n', k, real(ol_poles(k)), imag(ol_poles(k)));
    end
    if any(real(ol_poles) > 0)
        fprintf('-> Stability: UNSTABLE (contains pole in Right-Half Plane)\n');
    else
        fprintf('-> Stability: STABLE\n');
    end
    fprintf('====================================================\n\n');

    % --- Plot & Save Open-Loop Pole-Zero Map ---
    fig = figure('Name', 'Open-Loop Pole Zero Map', 'Color', 'w', 'Position', [100, 100, 750, 500], 'Visible', 'off');
    pzplot(sys_ss);
    grid on;
    title('Open-Loop Pole-Zero Map (Inverted Pendulum on Cart)', 'FontSize', 12, 'FontWeight', 'bold');
    xlabel('Real Axis (seconds^{-1})', 'FontSize', 11);
    ylabel('Imaginary Axis (seconds^{-1})', 'FontSize', 11);
    saveas(fig, 'open_loop_pzmap.png');
    close(fig);
end
