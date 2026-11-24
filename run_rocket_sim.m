function [log, sim] = run_rocket_sim(profile, varargin)
% RUN_ROCKET_SIM  Run the 3D rocket ascent simulation (F1-F4 in the C++ simulator), animated.
%
%   run_rocket_sim(1)                       % R1, animated side + top views
%   run_rocket_sim(4, 'Speed', 20)          % R4, 20 simulation steps (2 s) per frame
%   log = run_rocket_sim(3, 'Display', false)   % headless (same as run_rocket_headless(3)) + plots
%
% Options (name/value):
%   'Display'      true    animate; keys: f frame (Earth-fixed / inertial), + - zoom, [ ] speed,
%                          space pause, r reset, F1-F4 rocket profile, 1-9,0 car profile, q/Esc quit
%   'Speed'        10      simulation steps (0.1 s each) per frame
%   'EarthFixed'   true    start in the Earth-fixed display frame (false = inertial LCI)
%   'MaxFrames'    Inf    stop the animation after this many frames (for scripted demos/tests)
%   'PlotResults'  true    post-run plots (rocket.plotResults) when the run finishes
%   'GifFile'      ''      record the animation to this animated GIF (e.g. 'rocket_R1.gif');
%                          recording stops when the flight ends (or the window is closed)
%   'GifEvery'     2       capture every N-th displayed frame (smaller file / faster GIF)
%   'GifDelay'     0.05    delay between GIF frames in seconds
if nargin < 1 || isempty(profile)
    profile = 1;
end
opts = struct('Display', true, 'Speed', 10, 'EarthFixed', true, 'PlotResults', true, 'MaxFrames', Inf, ...
    'GifFile', '', 'GifEvery', 2, 'GifDelay', 0.05);
for k = 1:2:numel(varargin)
    opts.(varargin{k}) = varargin{k + 1};
end

sim = rocket.Simulation();
sim.time_multiplier = opts.Speed;
sim.earth_fixed_view = opts.EarthFixed;
sim.reset(rocket.loadProfile(profile));

if ~opts.Display
    while sim.is_running
        sim.update(1000);
    end
    sim.printStats();
    log = sim.getLog();
    if opts.PlotResults
        rocket.plotResults(log);
    end
    return;
end

viewer = rocket.Viewer();
fig = viewer.fig;
setappdata(fig, 'akfsf_keys', {});
set(fig, 'KeyPressFcn', @onKey);
results_plotted = false;
log = [];
frames = 0;
gif = struct('file', opts.GifFile, 'active', ~isempty(opts.GifFile), 'count', 0, 'size', []);
while ishandle(fig) && frames < opts.MaxFrames
    frames = frames + 1;
    keys = getappdata(fig, 'akfsf_keys');
    setappdata(fig, 'akfsf_keys', {});
    for k = 1:numel(keys)
        key = keys{k};
        switch key
            case {'escape', 'q'}
                log = sim.getLog();
                close(fig);
                return;
            case 'space'
                sim.togglePauseSimulation();
            case 'r'
                sim.reset();
                results_plotted = false;
            case 'f'
                sim.toggleViewFrame();
            case {'add', 'equal', 'plus', '+'}
                sim.increaseZoom();
            case {'subtract', 'hyphen', 'minus', '-'}
                sim.decreaseZoom();
            case {'rightbracket', ']'}
                sim.increaseTimeMultiplier();
            case {'leftbracket', '['}
                sim.decreaseTimeMultiplier();
            case {'f1', 'f2', 'f3', 'f4'}
                sim.reset(rocket.loadProfile(str2double(key(2))));
                results_plotted = false;
            otherwise
                d = str2double(regexprep(key, '^(numpad)', ''));
                if ~isnan(d) && d >= 0 && d <= 9
                    close(fig);
                    run_car_sim(d);
                    return;
                end
        end
    end

    was_running = sim.is_running;
    sim.update();
    viewer.render(sim);
    drawnow;
    if gif.active && (mod(frames - 1, opts.GifEvery) == 0 || ~sim.is_running)
        gif = writeGifFrame(gif, fig, opts.GifDelay);
        if ~sim.is_running
            gif.active = false;
            fprintf('Saved %d frames to %s\n', gif.count, gif.file);
        end
    end
    if was_running && ~sim.is_running && ~results_plotted
        sim.printStats();
        log = sim.getLog();
        if opts.PlotResults
            rocket.plotResults(log);
            figure(fig);
        end
        results_plotted = true;
    end
    if ~sim.is_running || sim.is_paused
        pause(0.05);
    else
        pause(0.001);
    end
end
if isempty(log)
    log = sim.getLog();
end
end

function gif = writeGifFrame(gif, fig, delay)
% Append the current figure contents to an animated GIF (base MATLAB/Octave only, no toolboxes)
rgb = frame2im(getframe(fig));
if isempty(gif.size)
    gif.size = [size(rgb, 1), size(rgb, 2)];
else
    % keep every frame the same size as the first (crop / pad if the window was resized)
    out = zeros(gif.size(1), gif.size(2), 3, 'like', rgb);
    h = min(gif.size(1), size(rgb, 1));
    w = min(gif.size(2), size(rgb, 2));
    out(1:h, 1:w, :) = rgb(1:h, 1:w, :);
    rgb = out;
end
[ind, map] = rgb2ind(rgb, 256);
if gif.count == 0
    imwrite(ind, map, gif.file, 'gif', 'LoopCount', Inf, 'DelayTime', delay);
else
    imwrite(ind, map, gif.file, 'gif', 'WriteMode', 'append', 'DelayTime', delay);
end
gif.count = gif.count + 1;
end

function onKey(src, evt)
% Queue key presses; the main loop processes them (works the same in MATLAB and Octave)
q = getappdata(src, 'akfsf_keys');
key_name = lower(evt.Key);
try
    ch = evt.Character;
catch
    ch = '';
end
if ~isempty(ch) && any(ch(1) == '[]+-')
    key_name = ch(1);
end
q{end + 1} = key_name;
setappdata(src, 'akfsf_keys', q);
end
