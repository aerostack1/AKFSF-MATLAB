function fig = plotResults(log, fig)
% PLOTRESULTS  Post-run plots for a car simulation log (from car.Simulation.getLog / run_car_sim).
%   Trajectory (truth, estimate, GPS, beacons) and estimation errors with 3-sigma bounds.
if nargin < 2 || isempty(fig)
    fig = figure('Name', ['Car results - ' log.profile], 'NumberTitle', 'off');
else
    clf(fig);
end

subplot(2, 3, [1 4], 'Parent', fig);
hold on; grid on; box on;
plot(log.beacons(2, :), log.beacons(1, :), 'y^', 'MarkerFaceColor', [0.8 0.8 0], 'MarkerSize', 4);
if ~isempty(log.gps)
    plot(log.gps(3, :), log.gps(2, :), 'x', 'Color', [0.5 0.5 0.5], 'MarkerSize', 4);
end
plot(log.truth(2, :), log.truth(1, :), 'g-', 'LineWidth', 1.5);
if ~isempty(log.estimate)
    plot(log.estimate(2, :), log.estimate(1, :), 'r-', 'LineWidth', 1);
end
axis equal;
pad = 30;
xl = [min(log.truth(2, :)) - pad, max(log.truth(2, :)) + pad];
yl = [min(log.truth(1, :)) - pad, max(log.truth(1, :)) + pad];
xlim(xl); ylim(yl);
xlabel('Y (m)'); ylabel('X (m)');   % X up, Y right, like the simulator display
title(sprintf('%s\n%s', log.profile, log.filter), 'Interpreter', 'none');
legend({'beacons', 'GPS', 'truth', 'estimate'}, 'Location', 'best');

t = log.filter_t;
e = log.error;
s = log.stats;
labels = {'X error (m)', 'Y error (m)', 'Heading error (deg)', 'Velocity error (m/s)'};
rm = [s.x_rmse, s.y_rmse, s.heading_rmse_deg, s.velocity_rmse];
scale = [1 1 180 / pi 1];
places = [2 3 5 6];
for k = 1:4
    subplot(2, 3, places(k), 'Parent', fig);
    hold on; grid on; box on;
    if ~isempty(t)
        plot(t, e(k, :) * scale(k), 'b-');
        if k <= 2
            sig = 3 * sqrt(max(log.pos_cov(k, :), 0));
            plot(t, sig, 'r--', t, -sig, 'r--');
        end
    end
    xlabel('Time (s)');
    ylabel(labels{k});
    title(sprintf('RMSE %.3f', rm(k)));
end
end
