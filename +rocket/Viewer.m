classdef Viewer < handle
    % VIEWER  MATLAB-figure replacement for the SDL display of the 3D rocket simulation
    % (RocketSimulation::render / renderSideView / renderTopView / renderText).
    %
    % Left panel: SIDE VIEW, altitude (up) vs downrange (right) with curved-Earth altitude arcs, the
    % ground (green), the Karman line (purple) and the target orbit altitude (blue).
    % Right panel: TOP VIEW. Earth-fixed frame: the ground track (downrange up, crossrange right) and the
    % blue line where the target orbit plane currently cuts the ground. Inertial frame: LCI Y up, -Z right.
    % Green = truth, red = filter estimate with its 3-sigma ellipse, white = GNSS fixes.
    % The vehicle icon is a simplified line + plume (the C++ schematic outline is not reproduced).
    properties
        fig
        ax_side
        ax_top
        hs = struct();     % side view handles
        ht = struct();     % top view handles
        hud_left
        hud_bottom
        hud_right
        hud_rmse
    end

    methods
        function obj = Viewer(fig)
            if nargin < 1 || isempty(fig)
                fig = figure('Name', 'AKFSF Simulations - Rocket', 'NumberTitle', 'off', 'Color', 'k');
            end
            obj.fig = fig;
            clf(fig);
            set(fig, 'Color', 'k', 'InvertHardcopy', 'off');
            obj.ax_side = axes('Parent', fig, 'Position', [0 0 0.625 1], 'Color', 'k', 'XColor', 'none', 'YColor', 'none');
            obj.ax_top = axes('Parent', fig, 'Position', [0.6275 0 0.3725 1], 'Color', 'k', 'XColor', 'none', 'YColor', 'none');
            obj.hs = makeHandles(obj.ax_side);
            obj.ht = makeHandles(obj.ax_top);
            obj.hs.ground = plot(obj.ax_side, NaN, NaN, '-', 'Color', [30 140 60] / 255, 'LineWidth', 1.5);
            obj.hs.karman = plot(obj.ax_side, NaN, NaN, '-', 'Color', [90 90 160] / 255);
            obj.hs.target = plot(obj.ax_side, NaN, NaN, '-', 'Color', [80 160 255] / 255);
            obj.ht.target = plot(obj.ax_top, NaN, NaN, '-', 'Color', [80 160 255] / 255);
            uistack_safe([obj.hs.ground, obj.hs.karman, obj.hs.target, obj.ht.target]);

            txt = {'Units', 'normalized', 'Color', 'w', 'FontName', 'FixedWidth', 'FontSize', 9, 'Interpreter', 'none'};
            obj.hud_left = text(0.01, 0.99, '', 'Parent', obj.ax_side, 'VerticalAlignment', 'top', txt{:});
            obj.hud_bottom = text(0.01, 0.01, '', 'Parent', obj.ax_side, 'VerticalAlignment', 'bottom', txt{:});
            obj.hud_right = text(0.03, 0.99, '', 'Parent', obj.ax_top, 'VerticalAlignment', 'top', txt{:});
            obj.hud_rmse = text(0.03, 0.01, '', 'Parent', obj.ax_top, 'VerticalAlignment', 'bottom', txt{:});
        end

        function render(obj, sim)
            if ~ishandle(obj.fig)
                return;
            end
            R = 6371000.0;
            off = [R; 0; 0];
            rk = sim.rocket_model;
            nf = sim.nav_filter;
            t_now = sim.time;
            ef = sim.earth_fixed_view;
            if ef
                C = sim.earthFixedRotation(t_now);
            else
                C = eye(3);
            end
            w = rk.c.earth_rate;
            n = sim.n;
            th = sim.t_hist(1:n);
            V = sim.view_size;
            pos = get(obj.fig, 'Position');

            % ================= SIDE VIEW (world X up, Y right) =================
            ax = obj.ax_side;
            truth = obj.toView(rk.s.r, t_now, ef, w);
            aspect = 0.625 * pos(3) / max(pos(4), 1);
            view_width = V * aspect;
            set(ax, 'XLim', truth(2) + 0.5 * view_width * [-1 1], 'YLim', truth(1) + 0.5 * V * [-1 1]);

            theta_vehicle = atan2(truth(2), truth(1) + R);
            half_span = min(pi, 0.75 * view_width / R + 1e-4);
            altitude = rk.getAltitude();
            step = niceStep(V / 5.0);
            alts = max(0.0, floor((altitude - V) / step) * step):step:(altitude + V);
            gx = []; gy = [];
            for a = alts
                [px, py] = altitudeArc(a, theta_vehicle, half_span, R);
                gx = [gx, px, NaN]; gy = [gy, py, NaN]; %#ok<AGROW>
            end
            theta_step = step / R;
            alt_low = max(0.0, altitude - V);
            alt_high = altitude + V;
            thetas = (floor((theta_vehicle - half_span) / theta_step) * theta_step):theta_step:(theta_vehicle + half_span);
            if numel(thetas) < 400
                for thv = thetas
                    gx = [gx, (R + alt_low) * cos(thv) - R, (R + alt_high) * cos(thv) - R, NaN]; %#ok<AGROW>
                    gy = [gy, (R + alt_low) * sin(thv), (R + alt_high) * sin(thv), NaN]; %#ok<AGROW>
                end
            end
            set(obj.hs.grid, 'XData', gy, 'YData', gx);
            [px, py] = altitudeArc(0.0, theta_vehicle, half_span, R);
            set(obj.hs.ground, 'XData', py, 'YData', px);
            [px, py] = altitudeArc(100000.0, theta_vehicle, half_span, R);
            set(obj.hs.karman, 'XData', py, 'YData', px);
            [px, py] = altitudeArc(sim.params.rocket.target_altitude, theta_vehicle, half_span, R);
            set(obj.hs.target, 'XData', py, 'YData', px);

            if ef
                pad = [0; 0; 0];
            else
                pad = rk.getPadPosition(t_now);
            end
            ps = V / 80.0;
            set(obj.hs.pad, 'XData', pad(2) + [-ps 0 ps], 'YData', pad(1) + [0 2 * ps 0]);

            tv = obj.toView(sim.truth_hist(:, 1:n), th, ef, w);
            fv = obj.toView(sim.filter_hist(:, 1:n), th, ef, w);
            set(obj.hs.truth_trail, 'XData', tv(2, :), 'YData', tv(1, :));
            set(obj.hs.filter_trail, 'XData', fv(2, :), 'YData', fv(1, :));
            if isempty(sim.gnss_hist)
                set(obj.hs.gnss, 'XData', NaN, 'YData', NaN);
            else
                gv = obj.toView(sim.gnss_hist(2:4, :), sim.gnss_hist(1, :), ef, w);
                set(obj.hs.gnss, 'XData', gv(2, :), 'YData', gv(1, :));
            end
            est = obj.toView(nf.position, t_now, ef, w);
            P = C * nf.covariance(1:3, 1:3) * C';
            m = V / 100.0;
            set(obj.hs.est, 'XData', est(2) + [m -m NaN m -m], 'YData', est(1) + [m -m NaN -m m]);
            e = util.generateEllipse(est(1), est(2), P(1, 1), P(2, 2), P(1, 2));
            set(obj.hs.ellipse, 'XData', e(2, :), 'YData', e(1, :));
            obj.drawIcon(obj.hs, rk, V, [truth(2); truth(1)], C' * [1; 0; 0], C' * [0; 1; 0]);

            % ================= TOP VIEW =================
            ax = obj.ax_top;
            centre = obj.project(rk.s.r, t_now, ef, w);      % [up; right]
            aspect = 0.3725 * pos(3) / max(pos(4), 1);
            view_width = V * aspect;
            set(ax, 'XLim', centre(2) + 0.5 * view_width * [-1 1], 'YLim', centre(1) + 0.5 * V * [-1 1]);

            step = niceStep(V / 5.0);
            gu = (floor((centre(1) - V) / step) * step):step:(centre(1) + V);
            gr = (floor((centre(2) - view_width) / step) * step):step:(centre(2) + view_width);
            xs = [repmat([centre(2) - view_width; centre(2) + view_width; NaN], 1, numel(gu)), ...
                  [gr; gr; nan(size(gr))]];
            ys = [[gu; gu; nan(size(gu))], ...
                  repmat([centre(1) - V; centre(1) + V; NaN], 1, numel(gr))];
            set(obj.ht.grid, 'XData', xs(:), 'YData', ys(:));

            if ef
                phi = linspace(-pi, pi, 1441);
                surf_lci = [R * cos(phi) - R; R * sin(phi); zeros(size(phi))];
                tr = obj.project(surf_lci, t_now * ones(size(phi)), ef, w);
                jump = [false, abs(diff(tr(1, :))) > R];
                up_ = tr(1, :); right_ = tr(2, :);
                up_(jump) = NaN; right_(jump) = NaN;
                set(obj.ht.target, 'XData', right_, 'YData', up_);
                padt = [0; 0];
            else
                set(obj.ht.target, 'XData', [0 0], 'YData', centre(1) + V * [-1 1]);
                padt = obj.project(rk.getPadPosition(t_now), t_now, ef, w);
            end
            c = util.generateCircle(padt(1), padt(2), V / 80.0);
            set(obj.ht.pad, 'XData', c(2, :), 'YData', c(1, :));

            tp = obj.project(sim.truth_hist(:, 1:n), th, ef, w);
            fp = obj.project(sim.filter_hist(:, 1:n), th, ef, w);
            set(obj.ht.truth_trail, 'XData', tp(2, :), 'YData', tp(1, :));
            set(obj.ht.filter_trail, 'XData', fp(2, :), 'YData', fp(1, :));
            if isempty(sim.gnss_hist)
                set(obj.ht.gnss, 'XData', NaN, 'YData', NaN);
            else
                gp = obj.project(sim.gnss_hist(2:4, :), sim.gnss_hist(1, :), ef, w);
                set(obj.ht.gnss, 'XData', gp(2, :), 'YData', gp(1, :));
            end
            e2 = obj.project(nf.position, t_now, ef, w);
            set(obj.ht.est, 'XData', e2(2) + [m -m NaN m -m], 'YData', e2(1) + [m -m NaN -m m]);
            e = util.generateEllipse(e2(1), e2(2), P(2, 2), P(3, 3), -P(2, 3));
            set(obj.ht.ellipse, 'XData', e(2, :), 'YData', e(1, :));
            obj.drawIcon(obj.ht, rk, V, [centre(2); centre(1)], C' * [0; 1; 0], -(C' * [0; 0; 1]));

            obj.renderText(sim);
        end
    end

    methods (Access = private)
        function p = toView(obj, lci, t, earth_fixed, w) %#ok<INUSL>
            % LCI positions (3xN) at times t (1xN) -> display frame (Earth-fixed rotates with the Earth)
            if ~earth_fixed || isempty(lci)
                p = lci;
                return;
            end
            R = 6371000.0;
            k = w / norm(w);
            a = -norm(w) * t;
            v = lci + [R; 0; 0];
            kv = [k(2) * v(3, :) - k(3) * v(2, :); k(3) * v(1, :) - k(1) * v(3, :); k(1) * v(2, :) - k(2) * v(1, :)];
            kdv = k' * v;
            ca = cos(a); sa = sin(a);
            p = v .* repmat(ca, 3, 1) + kv .* repmat(sa, 3, 1) + k * (kdv .* (1 - ca));
            p(1, :) = p(1, :) - R;
        end

        function g = project(obj, lci, t, earth_fixed, w)
            % Top-view projection: returns [screen up; screen right] (2xN)
            if earth_fixed
                R = 6371000.0;
                ef = obj.toView(lci, t, true, w);
                r = ef + repmat([R; 0; 0], 1, size(ef, 2));
                rn = sqrt(sum(r .^ 2, 1));
                u = r ./ repmat(rn, 3, 1);
                g = [R * atan2(u(2, :), u(1, :)); -R * asin(max(-1, min(1, u(3, :))))];
            else
                g = [lci(2, :); -lci(3, :)];
            end
        end

        function drawIcon(obj, h, rk, V, centre, axis_up, axis_right) %#ok<INUSL>
            % Simplified vehicle: a line along the projected body axis (foreshortened), plus a plume
            b = util.quatRotate(rk.s.q, [1; 0; 0]);
            b_up = b' * axis_up;
            b_right = b' * axis_right;
            fs = max(0.15, sqrt(b_up ^ 2 + b_right ^ 2));
            ang = atan2(b_right, b_up);
            if rk.isFullStack(), len = 9.6; else, len = 3.6; end
            diameter = max(3.7, (V / 11.0) / len);
            L = len * diameter * fs;
            d = [sin(ang); cos(ang)];   % [right; up]
            p1 = centre - 0.5 * L * d;
            p2 = centre + 0.5 * L * d;
            set(h.icon, 'XData', [p1(1) p2(1)], 'YData', [p1(2) p2(2)]);
            if rk.isThrusting()
                p3 = p1 - 0.35 * L * d;
                set(h.plume, 'XData', [p1(1) p3(1)], 'YData', [p1(2) p3(2)]);
            else
                set(h.plume, 'XData', NaN, 'YData', NaN);
            end
        end

        function renderText(obj, sim)
            rk = sim.rocket_model;
            nf = sim.nav_filter;
            p = sim.params;
            DEG = pi / 180;
            if ~p.gnss_enabled
                gs = 'OFF';
            elseif sim.gnss_locked_out
                gs = 'LOCKED OUT (CoCom)';
            elseif p.gnss_cocom_limit
                gs = 'ON (CoCom-limited)';
            else
                gs = 'ON';
            end
            status = '';
            if sim.is_paused, status = 'PAUSED'; end
            if ~sim.is_running, status = 'FINISHED'; end
            if sim.earth_fixed_view
                frame_txt = 'Earth-fixed frame: the pad (green) stays put';
            else
                frame_txt = 'Inertial frame: the pad (green) moves with the Earth';
            end
            set(obj.hud_left, 'String', { ...
                sprintf('Profile: %s', p.profile_name), ...
                sprintf('Time: T+%0.1f s (x%d)', sim.time, sim.time_multiplier), ...
                sprintf('GNSS: %s (%0.0f Hz)', gs, p.gnss_update_rate), ...
                sprintf('IMU: 3-axis gyro + accel (%0.0f Hz)', 1.0 / p.time_step), status});
            set(obj.hud_bottom, 'String', { ...
                'SIDE VIEW: altitude (up) vs downrange (right)', frame_txt, '', ...
                'Reset: r  Pause: space  Speed: [ / ]  Frame: f  Quit: q / Esc', ...
                sprintf('Zoom: + / -, view %0.1f km', sim.view_size / 1000.0), ...
                'Car Profiles: 1 - 9,0   Rocket Profiles: F1 - F4', ...
                'Green: truth  Red: filter + 3-sigma  White: GNSS'});

            o = rk.getOrbit();
            if ~o.bound
                os = 'Orbit: escape';
            elseif o.periapsis_altitude < 0
                os = sprintf('Orbit: suborbital, apo %0.0f km', o.apoapsis_altitude / 1000);
            else
                os = sprintf('Orbit: %0.0f x %0.0f km, i %0.2f deg', o.periapsis_altitude / 1000, o.apoapsis_altitude / 1000, o.inclination / DEG);
            end
            R = 6371000.0;
            efp = sim.earthFixedRotation(sim.time) * (rk.s.r + [R; 0; 0]);
            u = efp / norm(efp);
            ground_cross = -R * asin(max(-1, min(1, u(3))));
            err = nf.position - rk.s.r;
            P = nf.covariance(1:3, 1:3);
            gb = nf.gyro_bias / DEG * 3600;
            ab = nf.accel_bias;
            q = util.quatMultiply(nf.attitude, util.quatConj(rk.s.q));
            att_err = 2 * acos(min(1, abs(q(1))));
            att3 = 3 * sqrt(max(real(eig(nf.covariance(7:9, 7:9)))));
            if sim.earth_fixed_view
                tv = 'TOP VIEW: ground track (downrange up)';
            else
                tv = 'TOP VIEW (inertial): downrange up';
            end
            lines = {tv, 'Vehicle (truth)', ['  ' rk.getPhaseName()], ...
                sprintf('  Alt %0.2f km  Speed %0.0f m/s', rk.getAltitude() / 1000, rk.getSpeed()), ...
                sprintf('  Mach %0.1f  q %0.1f kPa  m %0.1f t', rk.getMach(), rk.getDynamicPressure() / 1000, rk.getMass() / 1000), ...
                sprintf('  FPA rel %0.1f / inrt %0.1f  Pitch %0.1f', rk.getRelativeFlightPathAngle() / DEG, rk.getFlightPathAngle() / DEG, rk.getPitchFromVertical() / DEG), ...
                sprintf('  Crossrange: ground %0.0f m, inertial %0.0f m', ground_cross, -rk.s.r(3)), ...
                ['  ' os], '', 'Navigation filter (15-state EKF)', ...
                sprintf('  Pos err %0.1f %0.1f %0.1f m', err(1), err(2), err(3)), ...
                sprintf('  3-sigma %0.1f %0.1f %0.1f m', 3 * sqrt(P(1, 1)), 3 * sqrt(P(2, 2)), 3 * sqrt(P(3, 3))), ...
                sprintf('  Vel err %0.2f m/s', norm(nf.velocity - rk.s.v)), ...
                sprintf('  Att err %0.3f deg (3-sigma %0.2f)', att_err / DEG, att3 / DEG), ...
                sprintf('  Gyro bias %0.1f %0.1f %0.1f deg/h', gb(1), gb(2), gb(3)), ...
                sprintf('  Acc bias %0.3f %0.3f %0.3f m/s2', ab(1), ab(2), ab(3)), ...
                sprintf('  GNSS used %d  rejected %d', nf.gnss_accepted, nf.gnss_rejected)};
            if any(abs(err) > 3 * sqrt(diag(P)))
                lines{end + 1} = '  Error outside 3-sigma!';
            end
            set(obj.hud_right, 'String', lines);
            s = sim.getStats();
            set(obj.hud_rmse, 'String', {'RMSE (whole run)', ...
                sprintf('  Pos X/Y/Z: %0.1f / %0.1f / %0.1f m', s.pos_rmse(1), s.pos_rmse(2), s.pos_rmse(3)), ...
                sprintf('  Vel: %0.2f m/s   Att: %0.3f deg', s.vel_rmse, s.att_rmse_deg)});
        end
    end
end

function h = makeHandles(ax)
hold(ax, 'on');
axis(ax, 'equal');
h = struct();
h.grid = plot(ax, NaN, NaN, '-', 'Color', [60 60 60] / 255);
h.pad = plot(ax, NaN, NaN, '-', 'Color', [30 200 80] / 255, 'LineWidth', 1.5);
h.truth_trail = plot(ax, NaN, NaN, '-', 'Color', [0 100 0] / 255, 'LineWidth', 1.5);
h.filter_trail = plot(ax, NaN, NaN, '-', 'Color', [110 0 0] / 255, 'LineWidth', 1.5);
h.plume = plot(ax, NaN, NaN, '-', 'Color', [1 140 / 255 0], 'LineWidth', 4);
h.icon = plot(ax, NaN, NaN, '-', 'Color', [0 1 0], 'LineWidth', 3);
h.gnss = plot(ax, NaN, NaN, 'x', 'Color', [1 1 1], 'MarkerSize', 5);
h.est = plot(ax, NaN, NaN, '-', 'Color', [1 0 0], 'LineWidth', 1.5);
h.ellipse = plot(ax, NaN, NaN, '-', 'Color', [1 0 0], 'LineWidth', 1.5);
end

function uistack_safe(handles)
% Send reference lines behind the trails (uistack is MATLAB-only, so reorder Children directly)
try
    for hh = handles
        ax = get(hh, 'Parent');
        ch = get(ax, 'Children');
        ch = [ch(ch ~= hh); hh];
        set(ax, 'Children', ch);
    end
catch
end
end

function s = niceStep(value)
magnitude = 10 ^ floor(log10(value));
residual = value / magnitude;
if residual < 1.5
    s = magnitude;
elseif residual < 3.5
    s = 2 * magnitude;
elseif residual < 7.5
    s = 5 * magnitude;
else
    s = 10 * magnitude;
end
end

function [px, py] = altitudeArc(altitude, theta_centre, half_span, R)
% Arc of constant altitude around the Earth centre (-R, 0), in world (X up, Y downrange)
theta = linspace(theta_centre - half_span, theta_centre + half_span, 240);
px = (R + altitude) * cos(theta) - R;
py = (R + altitude) * sin(theta);
end
