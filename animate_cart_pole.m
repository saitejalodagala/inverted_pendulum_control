%% =========================================================================
% ANIMATE_CART_POLE.M
% Real-Time 2D Visual Physics Animation & Telemetry Dashboard
% Inverted Pendulum on a Cart Control Project
% =========================================================================

function animate_cart_pole(sim_data, p, export_gif)
    if nargin < 1 || isempty(sim_data)
        [~, sim_data] = simulate_and_compare();
    end
    if nargin < 2 || isempty(p)
        p = parameters();
    end
    if nargin < 3
        export_gif = true;
    end

    % Choose which controller to visualize (default: LQG / LQR)
    t = sim_data.t;
    x_hist = sim_data.x_lqg;
    u_hist = sim_data.u_lqg;

    % Cart and Pendulum Geometry for Rendering
    cart_w = 0.35;    % Cart width (m)
    cart_h = 0.18;    % Cart height (m)
    wheel_r = 0.04;   % Wheel radius (m)
    rod_len = 2 * p.l;% Total visual rod length (m)
    bob_r = 0.045;    % Bob radius (m)

    % Determine figure visibility (visible if interactive desktop, off if batch)
    if isdeployed || ~usejava('desktop')
        fig_vis = 'off';
    else
        fig_vis = 'on';
    end

    % Setup Figure Window
    fig = figure('Name', 'Inverted Pendulum: Real-Time Dynamic Animation', ...
                 'Color', [0.95, 0.96, 0.98], 'Position', [50, 50, 1100, 650], ...
                 'Visible', fig_vis);
    
    % Main Animation Subplot (Top)
    ax_anim = subplot(3, 2, [1, 2, 3, 4]);
    hold(ax_anim, 'on');
    grid(ax_anim, 'on');
    box(ax_anim, 'on');
    axis(ax_anim, 'equal');
    xlim(ax_anim, [-0.6, p.x_ref + 0.8]);
    ylim(ax_anim, [-0.25, rod_len + 0.35]);
    xlabel(ax_anim, 'Track Position (m)', 'FontSize', 11, 'FontWeight', 'bold');
    ylabel(ax_anim, 'Height (m)', 'FontSize', 11, 'FontWeight', 'bold');
    title(ax_anim, 'Inverted Pendulum Dynamic Balancing (LQG / Kalman Control)', ...
          'FontSize', 13, 'FontWeight', 'bold');

    % Ground track line
    plot(ax_anim, [-2, 4], [-wheel_r, -wheel_r], 'k-', 'LineWidth', 2.5);
    % Target reference vertical dashed line
    xline(ax_anim, p.x_ref, 'g--', 'LineWidth', 2, 'DisplayName', 'Target Position (x_{ref})');
    text(ax_anim, p.x_ref + 0.02, rod_len + 0.15, sprintf('Target: %.1f m', p.x_ref), ...
        'Color', [0, 0.6, 0], 'FontWeight', 'bold', 'FontSize', 10);

    % Graphical objects
    % Wheels
    wheel_left = rectangle(ax_anim, 'Position', [0, 0, 2*wheel_r, 2*wheel_r], ...
                           'Curvature', [1, 1], 'FaceColor', [0.2, 0.2, 0.2], 'EdgeColor', 'k');
    wheel_right = rectangle(ax_anim, 'Position', [0, 0, 2*wheel_r, 2*wheel_r], ...
                            'Curvature', [1, 1], 'FaceColor', [0.2, 0.2, 0.2], 'EdgeColor', 'k');
    % Cart Body
    cart_body = rectangle(ax_anim, 'Position', [0, 0, cart_w, cart_h], ...
                          'Curvature', [0.1, 0.1], 'FaceColor', [0.25, 0.45, 0.85], 'EdgeColor', [0.1, 0.2, 0.5], 'LineWidth', 1.5);
    % Pivot Point
    pivot_pt = plot(ax_anim, 0, 0, 'ko', 'MarkerFaceColor', [1, 0.8, 0], 'MarkerSize', 8);
    % Pendulum Rod
    rod_line = plot(ax_anim, [0, 0], [0, rod_len], 'Color', [0.85, 0.2, 0.2], 'LineWidth', 4);
    % Pendulum Bob
    bob_pt = rectangle(ax_anim, 'Position', [0, 0, 2*bob_r, 2*bob_r], ...
                       'Curvature', [1, 1], 'FaceColor', [0.9, 0.1, 0.1], 'EdgeColor', 'k', 'LineWidth', 1.2);
    % Force Arrow Annotation
    force_quiver = quiver(ax_anim, 0, 0, 0, 0, 0, 'Color', [0.8, 0.4, 0.0], 'LineWidth', 2.5, 'MaxHeadSize', 2);

    % Telemetry HUD Text
    hud_text = text(ax_anim, -0.5, rod_len + 0.15, '', 'FontSize', 10, ...
                    'FontName', 'Courier', 'FontWeight', 'bold', ...
                    'BackgroundColor', [1, 1, 1, 0.85], 'EdgeColor', [0.6, 0.6, 0.6]);

    % Live Plot Subplot 1: Cart Position vs Time (Bottom Left)
    ax_pos = subplot(3, 2, 5);
    hold(ax_pos, 'on'); grid(ax_pos, 'on'); box(ax_pos, 'on');
    plot(ax_pos, t, p.x_ref * ones(size(t)), 'g--', 'LineWidth', 1.2);
    pos_line = plot(ax_pos, t(1), x_hist(1, 1), 'b-', 'LineWidth', 1.6);
    xlim(ax_pos, [0, p.t_end]);
    ylim(ax_pos, [-0.2, max(p.x_ref * 1.3, 1.2)]);
    xlabel(ax_pos, 'Time (s)', 'FontSize', 9);
    ylabel(ax_pos, 'Position x (m)', 'FontSize', 9);
    title(ax_pos, 'Cart Position Tracking', 'FontSize', 10, 'FontWeight', 'bold');

    % Live Plot Subplot 2: Pendulum Angle vs Time (Bottom Right)
    ax_th = subplot(3, 2, 6);
    hold(ax_th, 'on'); grid(ax_th, 'on'); box(ax_th, 'on');
    plot(ax_th, t, zeros(size(t)), 'k--', 'LineWidth', 1.0);
    th_line = plot(ax_th, t(1), rad2deg(x_hist(1, 3)), 'r-', 'LineWidth', 1.6);
    xlim(ax_th, [0, p.t_end]);
    ylim(ax_th, [-15, 15]);
    xlabel(ax_th, 'Time (s)', 'FontSize', 9);
    ylabel(ax_th, 'Angle \theta (deg)', 'FontSize', 9);
    title(ax_th, 'Pendulum Angle (deg)', 'FontSize', 10, 'FontWeight', 'bold');

    % Frame Decimation for smooth 30 FPS playback
    fps = 25;
    skip_frames = max(1, round((1 / fps) / p.dt));
    gif_filename = 'inverted_pendulum_animation.gif';

    fprintf('Rendering 2D Animation and Generating GIF (%s)...\n', gif_filename);
    frame_count = 0;
    for k = 1:skip_frames:length(t)
        if ~ishandle(fig)
            break;
        end

        xk = x_hist(k, 1);
        thk = x_hist(k, 3);
        uk = u_hist(k);
        tk = t(k);

        % Update Cart
        cart_x0 = xk - cart_w / 2;
        cart_y0 = wheel_r;
        set(cart_body, 'Position', [cart_x0, cart_y0, cart_w, cart_h]);

        % Update Wheels
        set(wheel_left,  'Position', [xk - cart_w/2 + 0.03, -wheel_r, 2*wheel_r, 2*wheel_r]);
        set(wheel_right, 'Position', [xk + cart_w/2 - 0.03 - 2*wheel_r, -wheel_r, 2*wheel_r, 2*wheel_r]);

        % Pivot Point (Top Center of Cart)
        pivot_x = xk;
        pivot_y = cart_y0 + cart_h;
        set(pivot_pt, 'XData', pivot_x, 'YData', pivot_y);

        % Pendulum Tip
        tip_x = pivot_x + rod_len * sin(thk);
        tip_y = pivot_y + rod_len * cos(thk);
        set(rod_line, 'XData', [pivot_x, tip_x], 'YData', [pivot_y, tip_y]);
        set(bob_pt, 'Position', [tip_x - bob_r, tip_y - bob_r, 2*bob_r, 2*bob_r]);

        % Force Vector Arrow (scaled for visualization)
        force_scale = 0.015;
        set(force_quiver, 'XData', pivot_x, 'YData', cart_y0 + cart_h/2, ...
                          'UData', uk * force_scale, 'VData', 0);

        % Telemetry HUD
        hud_str = sprintf('Time:    %5.2f s\nCart x:  %+5.2f m\nAngle:   %+5.1f deg\nForce u: %+5.1f N', ...
                          tk, xk, rad2deg(thk), uk);
        set(hud_text, 'String', hud_str);

        % Update Scope traces
        set(pos_line, 'XData', t(1:k), 'YData', x_hist(1:k, 1));
        set(th_line,  'XData', t(1:k), 'YData', rad2deg(x_hist(1:k, 3)));

        drawnow limitrate;

        % Capture frame for GIF export if enabled
        if export_gif
            frame_count = frame_count + 1;
            frame = getframe(fig);
            img = frame2im(frame);
            [A_img, map] = rgb2ind(img, 256);
            if frame_count == 1
                imwrite(A_img, map, gif_filename, 'gif', 'LoopCount', Inf, 'DelayTime', 1/fps);
            else
                imwrite(A_img, map, gif_filename, 'gif', 'WriteMode', 'append', 'DelayTime', 1/fps);
            end
        end
    end
    close(fig);
    fprintf('Animation Complete and Exported to %s\n', gif_filename);
end
