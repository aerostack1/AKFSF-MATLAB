function results = run_rocket_headless(profiles)
% RUN_ROCKET_HEADLESS  Run full rocket ascents without a window (AKFSF-Rocket-Headless).
%
%   run_rocket_headless(1)          % profile R1
%   run_rocket_headless(1:4)        % all four profiles
%   res = run_rocket_headless(3);   % also returns the logs (res(k).log) and stats (res(k).stats)
%
% Prints the flight events, the final orbit and the navigation filter's error statistics in the
% same format as the C++ headless runner, plus the mean position NEES.
if nargin < 1
    profiles = 1;
end
results = struct('profile', {}, 'stats', {}, 'log', {});
for profile = profiles(:)'
    if profile < 1 || profile > 4
        error('run_rocket_headless:profile', 'Profile must be 1 - 4');
    end
    sim = rocket.Simulation();
    sim.reset(rocket.loadProfile(profile));
    while sim.is_running
        sim.update(100);
    end
    rk = sim.rocket_model;
    o = rk.getOrbit();
    fprintf('Final: %s, orbit %.1f x %.1f km, inclination %.2f deg, max-Q %.1f kPa\n', ...
        rk.getPhaseName(), o.periapsis_altitude / 1000.0, o.apoapsis_altitude / 1000.0, ...
        o.inclination * 180.0 / pi, rk.getMaxDynamicPressure() / 1000.0);
    sim.printStats();
    results(end + 1) = struct('profile', profile, 'stats', sim.getStats(), 'log', sim.getLog()); %#ok<AGROW>
end
end
