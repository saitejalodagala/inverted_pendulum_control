%% =========================================================================
% RUN_ALL.M
% Master Automation Script for Inverted Pendulum Control Mini-Project
% Inverted Pendulum on a Cart Control Project
% =========================================================================

function run_all()
    clear; close all; clc;

    fprintf('=========================================================================\n');
    fprintf('           INVERTED PENDULUM ON CART CONTROL MINI-PROJECT                \n');
    fprintf('               MATLAB & SIMULINK BENCHMARK SUITE                         \n');
    fprintf('=========================================================================\n\n');

    % Step 1: System Parameters
    fprintf('-> Step 1: Initializing System Parameters...\n');
    p = parameters();

    % Step 2: Linear Model & Stability Analysis
    fprintf('-> Step 2: Performing Linearization and Controllability/Observability...\n');
    [sys_ss, A, B, C, D, G_x, G_theta] = linear_model(p);

    % Step 3: Controller Synthesis & Simulation Comparison
    fprintf('-> Step 3: Synthesizing PID, LQR, and LQG Controllers & Simulating...\n');
    [metrics_table, sim_data] = simulate_and_compare();

    % Step 4: Build Programmatic Simulink Model
    try
        fprintf('-> Step 4: Building and Executing Programmatic Simulink Model (.slx)...\n');
        build_simulink_model();
    catch ME
        fprintf('Simulink Generation Note: %s\n', ME.message);
    end

    % Step 5: Real-Time 2D Visual Animation
    fprintf('-> Step 5: Launching Real-Time 2D Dynamic Animation Dashboard...\n');
    animate_cart_pole(sim_data, p, true);

    fprintf('\n=========================================================================\n');
    fprintf('              PROJECT EXECUTION COMPLETED SUCCESSFULLY!                  \n');
    fprintf(' Generated Files in Workspace:\n');
    fprintf('  1. open_loop_pzmap.png            - Open-loop pole-zero constellation\n');
    fprintf('  2. comparison_response.png        - PID vs LQR vs LQG trajectory curves\n');
    fprintf('  3. kalman_estimation.png          - Kalman filter state reconstruction\n');
    fprintf('  4. inverted_pendulum_animation.gif - 2D dynamic animation GIF\n');
    fprintf('  5. inverted_pendulum_sim.slx      - Simulink block diagram model\n');
    fprintf('=========================================================================\n\n');
end
