function results = quantum_imu_test(full_plots, make_plots)
% QUANTUM_IMU_TEST  Compare the GNSS-denied rocket profiles (R2, R4) with progressively better inertial sensing.
%
%   quantum_imu_test                % table + one comparison figure per profile
%   quantum_imu_test(true)          % also the standard rocket.plotResults figures for every case (8 figures)
%   res = quantum_imu_test;         % also returns the logs: res(k).profile, res(k).case, res(k).log
%   res = quantum_imu_test(false, false)   % table and logs only, no figures
%
% Cases: A baseline MEMS/tactical IMU; B perfect IMU, filter not retuned; C perfect IMU, filter
% retuned for quantum-grade sensors; D C + near-perfect pre-launch alignment.
if nargin < 1
    full_plots = false;
end
if nargin < 2
    make_plots = true;
end
cases = {
    'A baseline (MEMS / tactical IMU)',            false, false, false
    'B perfect IMU, filter not retuned',           true,  false, false
    'C perfect IMU, filter retuned (quantum Q)',   true,  true,  false
    'D C + near-perfect pre-launch alignment',     true,  true,  true
    };
colors = [0.85 0.33 0.10; 0.47 0.67 0.19; 0.00 0.45 0.74; 0.49 0.18 0.56];
results = struct('profile', {}, 'case', {}, 'log', {});
for profile = [2 4]
    fprintf('\n===== Profile R%d =====\n', profile);
    fprintf('%-44s %10s %10s %10s %9s %9s %8s\n', 'case', 'posRMSE', 'final|e|', 'final3sig', 'velRMSE', 'attRMSE', 'NEES');
    logs = cell(1, size(cases, 1));
    for c = 1:size(cases, 1)
        p = rocket.loadProfile(profile);
        sim = rocket.Simulation();
        if cases{c, 2}            % perfect sensor data
            p.gyro_noise_std = 0; p.gyro_bias = zeros(3, 1);
            p.accel_noise_std = 0; p.accel_bias = zeros(3, 1);
        end
        if cases{c, 3}            % tell the filter the IMU is quantum grade
            nf = sim.nav_filter;
            nf.ACCEL_NOISE_PSD = 1e-12; nf.GYRO_NOISE_PSD = 1e-14;
            nf.GYRO_BIAS_PSD = 1e-20;  nf.ACCEL_BIAS_PSD = 1e-18;
            p.init_gyro_bias_std = 1e-9; p.init_accel_bias_std = 1e-8;
        end
        if cases{c, 4}            % alignment limited only by tiny residuals
            p.align_position_std = 0.01; p.align_velocity_std = 1e-4;
            p.align_tilt_std = 1e-6; p.align_azimuth_std = 1e-6;
        end
        p.profile_name = sprintf('R%d %s', profile, cases{c, 1});
        sim.reset(p, false);
        while sim.is_running
            sim.update(1000);
        end
        L = sim.getLog(); s = L.stats;
        logs{c} = L;
        results(end + 1) = struct('profile', profile, 'case', cases{c, 1}, 'log', L); %#ok<AGROW>
        e_end = norm(L.error(1:3, end));
        sig_end = 3 * sqrt(sum(L.pos_cov(1:3, end)));
        fprintf('%-44s %10.1f %10.1f %10.1f %9.3f %9.4f %8.2f\n', cases{c, 1}, norm(s.pos_rmse), ...
            e_end, sig_end, s.vel_rmse, s.att_rmse_deg, s.mean_pos_nees);
        if full_plots
            rocket.plotResults(L);
        end
    end
    if make_plots
        plotComparison(profile, cases(:, 1), logs, colors);
    end
end
if nargout == 0
    clear results;
end
end

function plotComparison(profile, names, logs, colors)
fig = figure('Name', sprintf('Quantum IMU comparison - R%d', profile), 'NumberTitle', 'off');
t_cut = gnssCutoff(logs{1});

% Position error vs filter 3-sigma (log scale: the cases span ~4 orders of magnitude)
ax = subplot(2, 2, [1 2], 'Parent', fig);
hold(ax, 'on');
h = gobjects(1, numel(logs));
for c = 1:numel(logs)
    L = logs{c};
    err = sqrt(sum(L.error(1:3, :) .^ 2, 1));
    sig3 = 3 * sqrt(sum(L.pos_cov(1:3, :), 1));
    h(c) = plot(ax, L.t, err, '-', 'Color', colors(c, :), 'LineWidth', 1.5);
    plot(ax, L.t, sig3, '--', 'Color', colors(c, :), 'LineWidth', 1.0);
end
set(ax, 'YScale', 'log');
markCutoff(ax, t_cut);
grid(ax, 'on'); xlabel(ax, 'Time (s)'); ylabel(ax, 'Position error (m)');
title(ax, sprintf('R%d: position error |e| (solid) vs filter 3\\sigma (dashed)', profile));
legend(ax, h, names, 'Location', 'northwest', 'Interpreter', 'none');

% Velocity error
ax = subplot(2, 2, 3, 'Parent', fig);
hold(ax, 'on');
for c = 1:numel(logs)
    plot(ax, logs{c}.t, logs{c}.error(4, :), '-', 'Color', colors(c, :), 'LineWidth', 1.2);
end
set(ax, 'YScale', 'log');
markCutoff(ax, t_cut);
grid(ax, 'on'); xlabel(ax, 'Time (s)'); ylabel(ax, 'Velocity error (m/s)'); title(ax, 'Velocity error');

% Attitude error
ax = subplot(2, 2, 4, 'Parent', fig);
hold(ax, 'on');
for c = 1:numel(logs)
    plot(ax, logs{c}.t, logs{c}.error(5, :) * 180 / pi, '-', 'Color', colors(c, :), 'LineWidth', 1.2);
end
set(ax, 'YScale', 'log');
markCutoff(ax, t_cut);
grid(ax, 'on'); xlabel(ax, 'Time (s)'); ylabel(ax, 'Attitude error (deg)'); title(ax, 'Attitude error');
end

function t_cut = gnssCutoff(L)
% Time of the last GNSS fix the filter used (CoCom cut-off), or NaN if none
t_cut = NaN;
try
    g = L.gnss;
    if isstruct(g) && isfield(g, 't') && ~isempty(g)
        t_cut = max([g.t]);
    elseif isnumeric(g) && ~isempty(g)
        t_cut = max(g(1, :));
    end
catch
end
end

function markCutoff(ax, t_cut)
if ~isnan(t_cut)
    yl = get(ax, 'YLim');
    plot(ax, [t_cut t_cut], yl, 'k:', 'HandleVisibility', 'off');
    text(ax, t_cut, yl(2), ' GNSS lost', 'VerticalAlignment', 'top', 'FontSize', 8);
    set(ax, 'YLim', yl);
end
end
