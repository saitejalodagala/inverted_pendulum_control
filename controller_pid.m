%% =========================================================================
% CONTROLLER_PID.M
% State-Space PID Controller for Inverted Pendulum on a Cart
% Inverted Pendulum on a Cart Control Project
% =========================================================================

function [u, pid_state] = controller_pid(t, x_state, x_ref, pid_params, pid_state_prev, dt)
    % State-Space PID with Non-Minimum Phase Dynamics Compensation:
    % Physics Insight: To move cart forward (x -> x_ref), controller must command
    % an initial backward nudge to tilt pendulum forward, then accelerate forward to balance.

    % Extract states
    x         = x_state(1);
    x_dot     = x_state(2);
    theta     = x_state(3);
    theta_dot = x_state(4);

    % Integral of Cart Position Error with Anti-Windup
    if nargin < 5 || isempty(pid_state_prev)
        int_e_x = 0;
    else
        int_e_x = pid_state_prev.int_e_x + (x_ref - x) * dt;
    end
    int_e_x = max(-1.5, min(1.5, int_e_x));
    pid_state.int_e_x = int_e_x;

    % Angle Stabilization Force (Primary fast stabilizing loop)
    u_pend = pid_params.Kp_th * theta + pid_params.Kd_th * theta_dot;

    % Position Regulation Force (Coupled through non-minimum phase zero)
    e_x = x_ref - x;
    u_cart = -pid_params.Kp_x * e_x + pid_params.Kd_x * x_dot - pid_params.Ki_x * int_e_x;

    % Total Control Force
    u_raw = u_pend + u_cart;

    % Actuator saturation limit
    u = max(pid_params.u_min, min(pid_params.u_max, u_raw));
end
