%% =========================================================================
% NONLINEAR_DYNAMICS.M
% Exact Nonlinear Equations of Motion for Inverted Pendulum on a Cart
% Inverted Pendulum on a Cart Control Project
% =========================================================================

function x_dot = nonlinear_dynamics(t, x_state, u, p)
    % x_state = [x; x_dot; theta; theta_dot]
    % u = control force applied to cart (N)
    % p = parameters structure

    if nargin < 4
        p = parameters();
    end

    % Extract states
    x         = x_state(1); %#ok<NASGU>
    x_d       = x_state(2);
    theta     = x_state(3);
    theta_d   = x_state(4);

    % System constants
    M = p.M;
    m = p.m;
    l = p.l;
    I = p.I;
    b = p.b;
    c = p.c;
    g = p.g;

    % Actuator saturation limit
    u_sat = max(p.u_min, min(p.u_max, u));

    % Trigonometric terms
    s = sin(theta);
    c_th = cos(theta);

    % Mass matrix determinant D(theta)
    D = (M + m) * (I + m * l^2) - (m * l * c_th)^2;

    % Generalized forces / coupling terms
    % Equation 1 (Cart):     (M + m)*x_dd + m*l*cos(th)*th_dd = u - b*x_d + m*l*th_d^2*sin(th)
    % Equation 2 (Pendulum): m*l*cos(th)*x_dd + (I + m*l^2)*th_dd = m*g*l*sin(th) - c*th_d
    
    term1 = u_sat - b * x_d + m * l * (theta_d^2) * s;
    term2 = m * g * l * s - c * theta_d;

    % Solve for accelerations x_ddot and theta_ddot
    x_dd     = ((I + m * l^2) * term1 - (m * l * c_th) * term2) / D;
    theta_dd = ((M + m) * term2 - (m * l * c_th) * term1) / D;

    % State derivative vector
    x_dot = [x_d;
             x_dd;
             theta_d;
             theta_dd];
end
