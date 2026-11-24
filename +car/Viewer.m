classdef Viewer < handle
    % VIEWER  MATLAB-figure replacement for the SDL display of the 2D car simulation (display.cpp +
    % Simulation::render / Car::render / BeaconMap::render).
    %
    % Draws the grid, beacons, the car (truth, green), the truth trail (dark green), the filter estimate
    % with its 3-sigma position ellipse (red), GPS fixes (white x), the GPS-denied zone (orange) and the
    % latest lidar returns (yellow), plus the HUD text. The view follows the car like the original and,
    % like the SDL display, world X points UP the screen and world Y points RIGHT (heading is measured
    % from X towards Y, i.e. clockwise on screen).
    properties
        fig
        ax
        h = struct();      % graphics handles
        hud_left
        hud_right
        hud_bottom
    end

    methods
        function obj = Viewer(fig)
            if nargin < 1 || isempty(fig)
                fig = figure('Name', 'AKFSF Simulations - Car', 'NumberTitle', 'off', 'Color', 'k');
            end
            obj.fig = fig;
            clf(fig);
            set(fig, 'Color', 'k', 'InvertHardcopy', 'off');
            obj.ax = axes('Parent', fig, 'Position', [0 0 1 1], 'Color', 'k', ...
                'XColor', 'none', 'YColor', 'none', 'NextPlot', 'add');
            ax = obj.ax;
            axis(ax, 'equal');
            hold(ax, 'on');

            % Background grid (GRID_SIZE 500, spacing 25)
            g = -500:25:500;
            gx = [g; g; nan(size(g))];
            gy = [-500 * ones(size(g)); 500 * ones(size(g)); nan(size(g))];
            grey = [101 101 101] / 255;
            plot(ax, [gx(:); gy(:)], [gy(:); gx(:)], '-', 'Color', grey, 'LineWidth', 0.5);

            obj.h.beacons = plot(ax, NaN, NaN, '^', 'Color', [1 1 0], 'MarkerSize', 4);
            obj.h.denied = plot(ax, NaN, NaN, '-', 'Color', [1 150 / 255 0], 'LineWidth', 1);
            obj.h.truth_trail = plot(ax, NaN, NaN, '-', 'Color', [0 100 0] / 255, 'LineWidth', 1);
            obj.h.filter_trail = plot(ax, NaN, NaN, '-', 'Color', [100 0 0] / 255, 'LineWidth', 1);
            obj.h.gps = plot(ax, NaN, NaN, 'x', 'Color', [1 1 1], 'MarkerSize', 5);
            obj.h.lidar = plot(ax, NaN, NaN, '-', 'Color', [201 201 0] / 255);
            obj.h.car_body = plot(ax, NaN, NaN, '-', 'Color', [0 1 0], 'LineWidth', 1.5);
            obj.h.car_wheels = plot(ax, NaN, NaN, '-', 'Color', [0 201 0] / 255, 'LineWidth', 1.5);
            obj.h.est_marker = plot(ax, NaN, NaN, '-', 'Color', [1 0 0], 'LineWidth', 1.5);
            obj.h.ellipse = plot(ax, NaN, NaN, '-', 'Color', [1 0 0], 'LineWidth', 1.5);

            obj.hud_left = text(0.01, 0.99, '', 'Parent', ax, 'Units', 'normalized', 'Color', 'w', ...
                'VerticalAlignment', 'top', 'FontName', 'FixedWidth', 'FontSize', 9, 'Interpreter', 'none');
            obj.hud_right = text(0.99, 0.99, '', 'Parent', ax, 'Units', 'normalized', 'Color', 'w', ...
                'VerticalAlignment', 'top', 'HorizontalAlignment', 'right', 'FontName', 'FixedWidth', ...
                'FontSize', 9, 'Interpreter', 'none');
            obj.hud_bottom = text(0.01, 0.01, '', 'Parent', ax, 'Units', 'normalized', 'Color', 'w', ...
                'VerticalAlignment', 'bottom', 'FontName', 'FixedWidth', 'FontSize', 9, 'Interpreter', 'none');
        end

        function render(obj, sim)
            if ~ishandle(obj.fig)
                return;
            end
            ax = obj.ax;
            p = sim.params;
            vs = sim.car_model.getVehicleState();

            % View follows the car (view_size metres tall, figure aspect ratio)
            pos = get(obj.fig, 'Position');
            aspect = pos(3) / max(pos(4), 1);
            half_h = sim.view_size / 2;
            % Like the SDL display: world X points up the screen and world Y to the right
            set(ax, 'XLim', vs.y + half_h * aspect * [-1 1], 'YLim', vs.x + half_h * [-1 1]);

            setxy(obj.h.beacons, sim.beacons.x, sim.beacons.y);
            if p.gps_denied_range > 0
                c = util.generateCircle(p.gps_denied_x, p.gps_denied_y, p.gps_denied_range);
                setxy(obj.h.denied, c(1, :), c(2, :));
            else
                setxy(obj.h.denied, NaN, NaN);
            end

            setxy(obj.h.truth_trail, sim.truth_hist(1, 1:sim.n), sim.truth_hist(2, 1:sim.n));
            setxy(obj.h.filter_trail, sim.filter_hist(1, 1:sim.nf), sim.filter_hist(2, 1:sim.nf));
            if isempty(sim.gps_hist)
                setxy(obj.h.gps, NaN, NaN);
            else
                setxy(obj.h.gps, sim.gps_hist(2, :), sim.gps_hist(3, :));
            end

            % Lidar returns (drawn from the true car position, like the original)
            L = sim.lidar_last;
            if isempty(L)
                setxy(obj.h.lidar, NaN, NaN);
            else
                ang = [L.theta] + vs.psi;
                rng_ = [L.range];
                xs = [vs.x * ones(size(ang)); vs.x + rng_ .* cos(ang); nan(size(ang))];
                ys = [vs.y * ones(size(ang)); vs.y + rng_ .* sin(ang); nan(size(ang))];
                setxy(obj.h.lidar, xs(:), ys(:));
            end

            % Car (truth): body outline, heading marker, steered front wheels
            body = [2 2 -2 -2 2; -1 1 1 -1 -1];
            marker = [0.5 -0.5 NaN 0.5 -0.5 NaN 0 3.5; 0.5 -0.5 NaN -0.5 0.5 NaN 0 0];
            car_pts = util.transformPoints([body, [NaN; NaN], marker], [vs.x; vs.y], vs.psi);
            setxy(obj.h.car_body, car_pts(1, :), car_pts(2, :));
            wheel = [-0.6 0.6 0.6 -0.6 -0.6; 0.3 0.3 -0.3 -0.3 0.3];
            wfl = util.transformPoints(wheel, [2; -1.6], vs.steering);
            wfr = util.transformPoints(wheel, [2; 1.6], vs.steering);
            wrl = util.transformPoints(wheel, [-2; -1.6], 0);
            wrr = util.transformPoints(wheel, [-2; 1.6], 0);
            nanc = [NaN; NaN];
            wheels = util.transformPoints([wfl, nanc, wfr, nanc, wrl, nanc, wrr], [vs.x; vs.y], vs.psi);
            setxy(obj.h.car_wheels, wheels(1, :), wheels(2, :));

            % Filter estimate + 3-sigma ellipse
            kf = sim.kalman_filter;
            if kf.isInitialised()
                fs = kf.getVehicleState();
                P = kf.getVehicleStatePositionCovariance();
                m = [fs.x + [0.5 -0.5 NaN 0.5 -0.5]; fs.y + [0.5 -0.5 NaN -0.5 0.5]];
                setxy(obj.h.est_marker, m(1, :), m(2, :));
                e = util.generateEllipse(fs.x, fs.y, P(1, 1), P(2, 2), P(1, 2));
                setxy(obj.h.ellipse, e(1, :), e(2, :));
            else
                fs = car.vehicleState();
                setxy(obj.h.est_marker, NaN, NaN);
                setxy(obj.h.ellipse, NaN, NaN);
            end

            % HUD
            onoff = {'OFF', 'ON'};
            status = '';
            if sim.is_paused, status = 'PAUSED'; end
            if ~sim.is_running, status = 'FINISHED'; end
            set(obj.hud_left, 'String', { ...
                sprintf('Profile: %s', p.profile_name), ...
                sprintf('Filter: %s', class(kf)), ...
                sprintf('Time: %0.2f (x%d)', sim.time, sim.time_multiplier), ...
                sprintf('GPS: %s (%0.1f Hz)', onoff{p.gps_enabled + 1}, p.gps_update_rate), ...
                sprintf('LIDAR: %s (%0.1f Hz)', onoff{p.lidar_enabled + 1}, p.lidar_update_rate), ...
                sprintf('GYRO: %s (%0.1f Hz)', onoff{p.gyro_enabled + 1}, p.gyro_update_rate), ...
                status});
            st = sim.getStats();
            set(obj.hud_right, 'String', { ...
                'Vehicle State', ...
                sprintf('    Velocity: %0.2f m/s', vs.V), ...
                sprintf('   Heading: %0.2f deg', vs.psi * 180 / pi), ...
                sprintf('X Position: %0.2f m', vs.x), ...
                sprintf('Y Position: %0.2f m', vs.y), ...
                '', 'Filter State', ...
                sprintf('    Velocity: %0.2f m/s', fs.V), ...
                sprintf('   Heading: %0.2f deg', fs.psi * 180 / pi), ...
                sprintf('X Position: %0.2f m', fs.x), ...
                sprintf('Y Position: %0.2f m', fs.y), ...
                '', ...
                sprintf('X Position RMSE: %0.2f m', st.x_rmse), ...
                sprintf('Y Position RMSE: %0.2f m', st.y_rmse), ...
                sprintf('   Heading RMSE: %0.2f deg', st.heading_rmse_deg), ...
                sprintf('  Velocity RMSE: %0.2f m/s', st.velocity_rmse)});
            set(obj.hud_bottom, 'String', { ...
                'Reset: r   Pause: space   Speed: [ / ]   Zoom: + / -   Quit: q / Esc', ...
                'Motion Profile: 1 - 9,0   3D Rocket Profile: F1 - F4'});
        end
    end
end

function setxy(h, x, y)
% Plot world (x, y) with x up the screen and y to the right
set(h, 'XData', y, 'YData', x);
end
