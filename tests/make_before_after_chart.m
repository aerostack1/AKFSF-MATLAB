function make_before_after_chart(out_file, profile)
% MAKE_BEFORE_AFTER_CHART  Executive summary chart: navigation error during ascent, today's inertial
% sensors vs quantum sensors, for one GNSS-denied mission (default R4, the capstone profile).
%
%   make_before_after_chart                          % writes docs/before_after.png
%   make_before_after_chart('my_chart.png', 2)       % profile R2 instead
if nargin < 1 || isempty(out_file)
    out_file = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'docs', 'before_after.png');
end
if nargin < 2
    profile = 4;
end
res = quantum_imu_test(false, false);
res = res([res.profile] == profile);
% Before = case A, After = case C, After + alignment = case D (see quantum_imu_test)
pick = [1 3 4];
names = {'Before: today''s inertial sensors', 'After: quantum sensors', ...
         'After: quantum sensors + precise launch alignment'};
short = {'Today''s sensors', 'Quantum sensors', 'Quantum + precise alignment'};
colors = hex2rgb({'#2a78d6', '#eb6834', '#1baf7a'});      % validated categorical slots 1-3
surface = hex2rgb({'#fcfcfb'});
ink = hex2rgb({'#0b0b0b'});
ink2 = hex2rgb({'#52514e'});

fig = figure('Color', surface, 'Position', [100 100 1400 720], 'Visible', 'off');
ax = axes('Parent', fig, 'Position', [0.08 0.12 0.62 0.70], 'Color', surface, ...
    'XColor', ink2, 'YColor', ink2, 'FontSize', 12, 'YScale', 'log', 'Box', 'off', ...
    'GridColor', [0.85 0.85 0.83], 'GridAlpha', 1, 'TickLength', [0 0]);
hold(ax, 'on');
L1 = res(1).log;
t_cut = max(L1.gnss(1, :));
t_end = L1.t(end);
ylo = 0.1; yhi = 3e4;
patch(ax, [t_cut t_end t_end t_cut], [ylo ylo yhi yhi], [0.93 0.93 0.91], 'EdgeColor', 'none', ...
    'HandleVisibility', 'off');
text(ax, t_cut + 8, yhi * 0.7, {'GNSS signal lost (T+75 s):', 'navigating on inertial sensors alone'}, ...
    'Color', ink2, 'FontSize', 11, 'VerticalAlignment', 'top');
h = gobjects(1, numel(pick));
e_end = zeros(1, numel(pick));
for k = 1:numel(pick)
    L = res(pick(k)).log;
    err = sqrt(sum(L.error(1:3, :) .^ 2, 1));
    err = max(err, ylo);
    h(k) = plot(ax, L.t, err, '-', 'Color', colors(k, :), 'LineWidth', 2.5);
    e_end(k) = err(end);
    plot(ax, t_end, e_end(k), 'o', 'MarkerSize', 8, 'MarkerFaceColor', colors(k, :), ...
        'MarkerEdgeColor', surface, 'LineWidth', 2, 'HandleVisibility', 'off');
end
% Direct end labels, spread apart (in log space) so they never overlap
y_lab = spreadLog(e_end, 3.0);
for k = 1:numel(pick)
    text(ax, t_end + 10, y_lab(k), sprintf('%s: %s', short{k}, formatDistance(e_end(k))), ...
        'Color', ink, 'FontSize', 12, 'FontWeight', 'bold', 'VerticalAlignment', 'middle', 'Clipping', 'off');
end
set(ax, 'XLim', [0 t_end], 'YLim', [ylo yhi], 'YTick', [0.1 1 10 100 1e3 1e4], ...
    'YTickLabel', {'0.1 m', '1 m', '10 m', '100 m', '1 km', '10 km'});
grid(ax, 'on'); ax.XGrid = 'off';
xlabel(ax, 'Time since launch (seconds)', 'Color', ink2, 'FontSize', 13);
ylabel(ax, 'Position error (log scale)', 'Color', ink2, 'FontSize', 13);
legend(ax, h, names, 'Location', 'northwest', 'FontSize', 11, 'TextColor', ink, ...
    'Color', surface, 'EdgeColor', [0.85 0.85 0.83], 'Location', 'southeast');
annotation(fig, 'textbox', [0.08 0.90 0.9 0.08], 'String', ...
    'How far off is the rocket''s own position estimate when GNSS is lost?', ...
    'FontSize', 18, 'FontWeight', 'bold', 'Color', ink, 'EdgeColor', 'none');
annotation(fig, 'textbox', [0.08 0.855 0.9 0.05], 'String', sprintf( ...
    'Simulated ascent to a 200 km orbit (profile R%d). Lower is better.', profile), ...
    'FontSize', 13, 'Color', ink2, 'EdgeColor', 'none');

out_dir = fileparts(out_file);
if ~isempty(out_dir) && ~exist(out_dir, 'dir')
    mkdir(out_dir);
end
exportgraphics(fig, out_file, 'Resolution', 150, 'BackgroundColor', surface);
close(fig);
fprintf('Wrote %s\n', out_file);
end

function y = spreadLog(v, min_ratio)
% Label positions near v, at least min_ratio apart (multiplicatively), keeping the order of v
[vs, order] = sort(v, 'descend');
ys = vs;
for k = 2:numel(ys)
    ys(k) = min(ys(k), ys(k - 1) / min_ratio);
end
y = zeros(size(v));
y(order) = ys;
end

function s = formatDistance(m)
if m >= 1000
    s = sprintf('%.1f km', m / 1000);
else
    s = sprintf('%.0f m', m);
end
end

function rgb = hex2rgb(hex)
rgb = zeros(numel(hex), 3);
for k = 1:numel(hex)
    h = hex{k};
    rgb(k, :) = [hex2dec(h(2:3)), hex2dec(h(4:5)), hex2dec(h(6:7))] / 255;
end
end
