function [log, sim] = run_car_sim(profile, filter_name, varargin)
% RUN_CAR_SIM  Run the 2D car simulation (AKFSF-Simulation, car mode).
%
%   run_car_sim                          % profile 1, working filter (filters.KalmanFilter), animated
%   run_car_sim(5, 'ekf_answer')         % profile 5 with the EKF answer
%   log = run_car_sim(8, 'ukf_answer', 'Display', false)   % headless, returns the log
%   run_car_sim(9, @() filters.EKFAnswer(), 'Speed', 10)   % function handle / object also accepted
%
% Options (name/value):
%   'Display'      true   animate in a figure; keys: 1-9,0 profile, F1-F4 rocket, space pause,
%                         r reset, [ ] speed, + - zoom, q/Esc quit
%   'Speed'        1      simulation steps per frame (time multiplier, changeable with [ ])
%   'MaxFrames'    Inf    stop the animation after this many frames (for scripted demos/tests)
%   'PlotResults'  true   post-run error plots (car.plotResults) when a run finishes
%   'Quiet'        false  suppress console output
%
% filter_name: 'kalmanfilter' (default), 'lkf_student', 'lkf_answer', 'ekf_student', 'ekf_answer',
%              'ukf_student', 'ukf_answer', a filter object, class name, or function handle.
if nargin < 1 || isempty(profile)
    profile = 1;
end
if nargin < 2 || isempty(filter_name)
    filter_name = 'kalmanfilter';
end
opts = struct('Display', true, 'Speed', 1, 'PlotResults', true, 'Quiet', false, 'MaxFrames', Inf);
for k = 1:2:numel(varargin)
    opts.(varargin{k}) = varargin{k + 1};
end

sim = car.Simulation(filters.create(filter_name));
sim.time_multiplier = opts.Speed;
sim.reset(car.loadProfile(profile), opts.Quiet);

if ~opts.Display
    while sim.is_running
        sim.update(1000);
    end
    if ~opts.Quiet
        sim.printStats();
    end
    log = sim.getLog();
    if opts.PlotResults
        car.plotResults(log);
    end
    return;
end

% ---- Interactive / animated mode ----
viewer = car.Viewer();
fig = viewer.fig;
setappdata(fig, 'akfsf_keys', {});
set(fig, 'KeyPressFcn', @onKey);
results_plotted = false;
log = [];
frames = 0;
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
                sim.reset([], opts.Quiet);
                results_plotted = false;
            case {'add', 'equal', 'plus'}
                sim.increaseZoom();
            case {'subtract', 'hyphen', 'minus'}
                sim.decreaseZoom();
            case {'rightbracket', ']'}
                sim.increaseTimeMultiplier();
            case {'leftbracket', '['}
                sim.decreaseTimeMultiplier();
            case {'f1', 'f2', 'f3', 'f4'}
                close(fig);
                run_rocket_sim(str2double(key(2)));
                return;
            otherwise
                d = str2double(regexprep(key, '^(numpad)', ''));
                if ~isnan(d) && d >= 0 && d <= 9
                    sim.reset(car.loadProfile(d), opts.Quiet);
                    results_plotted = false;
                end
        end
    end

    was_running = sim.is_running;
    sim.update();
    viewer.render(sim);
    drawnow;
    if was_running && ~sim.is_running && ~results_plotted
        if ~opts.Quiet
            sim.printStats();
        end
        log = sim.getLog();
        if opts.PlotResults
            car.plotResults(log);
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

function onKey(src, evt)
% Queue key presses; the main loop processes them (works the same in MATLAB and Octave)
q = getappdata(src, 'akfsf_keys');
key_name = lower(evt.Key);
try
    ch = evt.Character;   % MATLAB: KeyData object, Octave: struct - both have .Key and .Character
catch
    ch = '';
end
if ~isempty(ch) && any(ch(1) == '[]+-')
    key_name = ch(1);
end
q{end + 1} = key_name;
setappdata(src, 'akfsf_keys', q);
end
