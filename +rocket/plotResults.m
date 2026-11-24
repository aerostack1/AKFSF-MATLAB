function fig = plotResults(log, fig)
% PLOTRESULTS  Post-run plots for a rocket simulation log (from rocket.Simulation.getLog / run_rocket_sim).
%   Trajectory (altitude vs downrange, ground track), position errors with 3-sigma bounds, velocity and
%   attitude errors, position NEES, and GNSS fixes (accepted / rejected by the gate).
if nargin < 2 || isempty(fig)
    fig = figure('Name', ['Rocket results - ' log.profile], 'NumberTitle', 'off');
else
    clf(fig);
end
R = 6371000.0;
t = log.t;
s = log.stats;

% Altitude vs downrange (inertial, along the curved Earth)
subplot(3, 3, 1, 'Parent', fig);
rc = log.truth + repmat([R; 0; 0], 1, numel(t));
alt = sqrt(sum(rc .^ 2, 1)) - R;
downrange = R * atan2(rc(2, :), rc(1, :));
re = log.estimate + repmat([R; 0; 0], 1, numel(t));
alt_e = sqrt(sum(re .^ 2, 1)) - R;
down_e = R * atan2(re(2, :), re(1, :));
plot(downrange / 1000, alt / 1000, 'g-', down_e / 1000, alt_e / 1000, 'r--');
grid on; xlabel('Downrange (km)'); ylabel('Altitude (km)');
title(log.profile, 'Interpreter', 'none');
legend({'truth', 'estimate'}, 'Location', 'southeast');

% Crossrange (inertial Z) vs time
subplot(3, 3, 2, 'Parent', fig);
plot(t, -log.truth(3, :) / 1000, 'g-', t, -log.estimate(3, :) / 1000, 'r--');
grid on; xlabel('Time (s)'); ylabel('Crossrange right, inertial (km)');
title('Crossrange');

% Altitude and phase
subplot(3, 3, 3, 'Parent', fig);
plot(t, log.altitude / 1000, 'k-');
hold on;
for k = 1:numel(log.events)
    plot([1 1] * log.events(k).time, [0 220], ':', 'Color', [0.5 0.5 0.5]);
end
grid on; xlabel('Time (s)'); ylabel('Altitude (km)'); title('Altitude / flight events');

% Position errors with 3-sigma
names = {'X (up)', 'Y (downrange)', 'Z (crossrange)'};
for k = 1:3
    subplot(3, 3, 3 + k, 'Parent', fig);
    sig = 3 * sqrt(max(log.pos_cov(k, :), 0));
    plot(t, log.error(k, :), 'b-', t, sig, 'r--', t, -sig, 'r--');
    grid on; xlabel('Time (s)'); ylabel(sprintf('%s error (m)', names{k}));
    title(sprintf('RMSE %.2f m', s.pos_rmse(k)));
end

subplot(3, 3, 7, 'Parent', fig);
plot(t, log.error(4, :), 'b-'); grid on;
xlabel('Time (s)'); ylabel('|Velocity error| (m/s)'); title(sprintf('RMSE %.3f m/s', s.vel_rmse));

subplot(3, 3, 8, 'Parent', fig);
plot(t, log.error(5, :) * 180 / pi, 'b-'); grid on;
xlabel('Time (s)'); ylabel('Attitude error (deg)'); title(sprintf('RMSE %.4f deg', s.att_rmse_deg));

subplot(3, 3, 9, 'Parent', fig);
semilogy(t, max(log.nees, 1e-6), 'b-'); hold on;
plot([t(1) t(end)], [3 3], 'k--');
if ~isempty(log.gnss)
    rej = log.gnss_used == 0;
    if any(rej)
        semilogy(log.gnss(1, rej), 3 * ones(1, sum(rej)), 'rx');
    end
end
grid on; xlabel('Time (s)'); ylabel('Position NEES');
title(sprintf('Mean NEES %.2f, GNSS used %d / rejected %d (x)', s.mean_pos_nees, s.gnss_accepted, s.gnss_rejected));
end
