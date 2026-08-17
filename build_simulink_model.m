%% =========================================================================
% BUILD_SIMULINK_MODEL.M
% Programmatic Simulink Model Generator and Automated Simulator
% Inverted Pendulum on a Cart Control Project
% =========================================================================

function build_simulink_model()
    fprintf('====================================================\n');
    fprintf('     BUILDING SIMULINK MODEL PROGRAMMATICALLY       \n');
    fprintf('====================================================\n');

    % Load model parameters and design state-feedback matrices
    p = parameters();
    [sys_ss, A, B, C, D] = linear_model(p);
    [K, N_bar] = controller_lqr(A, B, C, D, p);

    % Assign variables to MATLAB Base Workspace for Simulink access
    assignin('base', 'p', p);
    assignin('base', 'A', A);
    assignin('base', 'B', B);
    assignin('base', 'C', C);
    assignin('base', 'D', D);
    assignin('base', 'K', K);
    assignin('base', 'N_bar', N_bar);
    assignin('base', 'x0', p.x0);
    assignin('base', 'x_ref', p.x_ref);
    assignin('base', 'u_max', p.u_max);
    assignin('base', 'u_min', p.u_min);

    model_name = 'inverted_pendulum_sim';

    % Close existing instance if open
    if bdIsLoaded(model_name)
        close_system(model_name, 0);
    end

    % Create new blank system
    new_system(model_name);
    load_system(model_name);

    % Configure Solver Settings (Runge-Kutta ode4 fixed-step)
    set_param(model_name, 'Solver', 'ode4');
    set_param(model_name, 'FixedStep', '0.005');
    set_param(model_name, 'StopTime', num2str(p.t_end));
    set_param(model_name, 'SaveTime', 'on');
    set_param(model_name, 'TimeSaveName', 'tout');

    % --- 1. Add Reference Input Block (Step) ---
    add_block('simulink/Sources/Step', [model_name, '/Cart_Ref']);
    set_param([model_name, '/Cart_Ref'], 'Time', '0.5', 'Before', '0', 'After', '1.0', ...
              'Position', [40, 100, 80, 130]);

    % --- 2. Add Precompensator Gain Block (N_bar) ---
    add_block('simulink/Math Operations/Gain', [model_name, '/N_bar_Gain']);
    set_param([model_name, '/N_bar_Gain'], 'Gain', 'N_bar', ...
              'Position', [130, 97, 180, 133]);

    % --- 3. Add Control Summing Junction [N_bar*r - K*x] ---
    add_block('simulink/Math Operations/Sum', [model_name, '/Sum_Control']);
    set_param([model_name, '/Sum_Control'], 'Inputs', '+-', ...
              'Position', [230, 105, 255, 135]);

    % --- 4. Add Actuator Saturation Block ---
    add_block('simulink/Discontinuities/Saturation', [model_name, '/Actuator_Saturation']);
    set_param([model_name, '/Actuator_Saturation'], 'UpperLimit', 'u_max', 'LowerLimit', 'u_min', ...
              'Position', [295, 105, 335, 135]);

    % --- 5. Add Disturbance Step Block (Impulse at t=4s) ---
    add_block('simulink/Sources/Pulse Generator', [model_name, '/Disturbance_Pulse']);
    set_param([model_name, '/Disturbance_Pulse'], ...
              'Period', '100', 'PulseWidth', '0.1', 'Amplitude', num2str(p.dist_force), ...
              'PhaseDelay', num2str(p.dist_time), 'Position', [295, 25, 340, 55]);

    % --- 6. Add Total Force Sum Junction (u + disturbance) ---
    add_block('simulink/Math Operations/Sum', [model_name, '/Sum_Plant_Force']);
    set_param([model_name, '/Sum_Plant_Force'], 'Inputs', '++', ...
              'Position', [380, 105, 405, 135]);

    % --- 7. Add State-Space Plant Model Block ---
    add_block('simulink/Continuous/State-Space', [model_name, '/Cart_Pole_Plant']);
    set_param([model_name, '/Cart_Pole_Plant'], ...
              'A', 'A', 'B', 'B', 'C', 'eye(4)', 'D', 'zeros(4,1)', ...
              'X0', 'x0', 'Position', [450, 90, 560, 150]);

    % --- 8. Add Demux Block to extract individual states ---
    add_block('simulink/Signal Routing/Demux', [model_name, '/State_Demux']);
    set_param([model_name, '/State_Demux'], 'Outputs', '4', ...
              'Position', [610, 75, 620, 165]);

    % --- 9. Add LQR State-Feedback Gain Block (Matrix K) ---
    add_block('simulink/Math Operations/Gain', [model_name, '/LQR_K_Gain']);
    set_param([model_name, '/LQR_K_Gain'], 'Gain', 'K', 'Multiplication', 'Matrix(K*u)', ...
              'Position', [380, 230, 440, 270], 'Orientation', 'left');

    % --- 10. Add Conversion Block for Angle (rad -> deg) ---
    add_block('simulink/Math Operations/Gain', [model_name, '/Rad2Deg']);
    set_param([model_name, '/Rad2Deg'], 'Gain', '180/pi', ...
              'Position', [670, 115, 710, 145]);

    % --- 11. Add Scopes for Telemetry ---
    add_block('simulink/Sinks/Scope', [model_name, '/Scope_Cart_Position']);
    set_param([model_name, '/Scope_Cart_Position'], 'Position', [760, 45, 800, 85]);

    add_block('simulink/Sinks/Scope', [model_name, '/Scope_Pendulum_Angle']);
    set_param([model_name, '/Scope_Pendulum_Angle'], 'Position', [760, 115, 800, 155]);

    add_block('simulink/Sinks/Scope', [model_name, '/Scope_Control_Force']);
    set_param([model_name, '/Scope_Control_Force'], 'Position', [380, 175, 420, 215]);

    % --- 12. Add To-Workspace Sinks for Post-Processing ---
    add_block('simulink/Sinks/To Workspace', [model_name, '/ToWS_States']);
    set_param([model_name, '/ToWS_States'], 'VariableName', 'sim_states', ...
              'SaveFormat', 'Array', 'Position', [760, 185, 820, 215]);

    add_block('simulink/Sinks/To Workspace', [model_name, '/ToWS_Force']);
    set_param([model_name, '/ToWS_Force'], 'VariableName', 'sim_force', ...
              'SaveFormat', 'Array', 'Position', [450, 175, 510, 205]);

    % --- 13. Connect Wiring / Signal Lines ---
    add_line(model_name, 'Cart_Ref/1', 'N_bar_Gain/1');
    add_line(model_name, 'N_bar_Gain/1', 'Sum_Control/1');
    add_line(model_name, 'Sum_Control/1', 'Actuator_Saturation/1');
    add_line(model_name, 'Actuator_Saturation/1', 'Sum_Plant_Force/2');
    add_line(model_name, 'Actuator_Saturation/1', 'Scope_Control_Force/1');
    add_line(model_name, 'Actuator_Saturation/1', 'ToWS_Force/1');
    add_line(model_name, 'Disturbance_Pulse/1', 'Sum_Plant_Force/1');
    add_line(model_name, 'Sum_Plant_Force/1', 'Cart_Pole_Plant/1');
    add_line(model_name, 'Cart_Pole_Plant/1', 'LQR_K_Gain/1');
    add_line(model_name, 'LQR_K_Gain/1', 'Sum_Control/2');
    add_line(model_name, 'Cart_Pole_Plant/1', 'State_Demux/1');
    add_line(model_name, 'Cart_Pole_Plant/1', 'ToWS_States/1');
    add_line(model_name, 'State_Demux/1', 'Scope_Cart_Position/1');
    add_line(model_name, 'State_Demux/3', 'Rad2Deg/1');
    add_line(model_name, 'Rad2Deg/1', 'Scope_Pendulum_Angle/1');

    % --- 14. Save Simulink Diagram (.slx) ---
    slx_path = fullfile(pwd, [model_name, '.slx']);
    save_system(model_name, slx_path);
    fprintf('Simulink Model Saved: %s\n', slx_path);

    % --- 15. Execute Simulation ---
    fprintf('Executing Simulink Simulation...\n');
    simOut = sim(model_name);
    fprintf('Simulink Simulation Succeeded!\n');
    fprintf('====================================================\n\n');
end
