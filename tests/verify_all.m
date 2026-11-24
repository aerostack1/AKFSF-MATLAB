function ok = verify_all(include_rocket, car_profiles)
% VERIFY_ALL  Run the car answer filters and the rocket profiles headless and compare with the
% original C++ results (tests/cpp_reference.m).
%
%   verify_all              % car LKF/EKF/UKF answers on profiles 1-9,0 + rocket R1-R4
%   verify_all(false)       % car only (fast)
%   verify_all(true, 1:8)   % car profiles 1-8 + rocket
%
% The port draws the same random numbers as the C++ build (util.MT19937 + libstdc++ distributions),
% so results should agree to the printed precision. The capstone profile 9 is chaotic enough (GPS
% dropouts, biased gyro) that last-bit floating-point differences can move its RMSE slightly; it is
% compared with a looser tolerance.
if nargin < 1
    include_rocket = true;
end
if nargin < 2
    car_profiles = [1:9, 0];
end
ref = cpp_reference();
ok = true;

fprintf('\n%-11s %-3s | %-31s | %-31s | %s\n', 'filter', 'p', 'MATLAB  X / Y / Hdg / V', 'C++  X / Y / Hdg / V', 'match');
for k = 1:size(ref.car, 1)
    name = ref.car{k, 1};
    p = ref.car{k, 2};
    if ~any(car_profiles == p)
        continue;
    end
    log = run_car_sim(p, name, 'Display', false, 'PlotResults', false, 'Quiet', true);
    s = log.stats;
    got = [s.x_rmse, s.y_rmse, s.heading_rmse_deg, s.velocity_rmse];
    exp_ = [ref.car{k, 3:6}];
    if p == 9
        tol = 0.05 * max(exp_, 1);
    else
        tol = 0.0011 * ones(1, 4) + 1e-4 * exp_;
    end
    match = all(abs(got - exp_) <= tol);
    ok = ok && match;
    fprintf('%-11s %-3d | %7.3f %7.3f %7.3f %7.3f | %7.3f %7.3f %7.3f %7.3f | %s\n', name, p, got, exp_, yesno(match));
end

if include_rocket
    fprintf('\nRocket profiles\n');
    for p = 1:4
        res = run_rocket_headless(p);
        s = res.stats;
        r = ref.rocket(p);
        got = [s.pos_rmse, s.vel_rmse, s.att_rmse_deg, s.gnss_accepted, s.gnss_rejected, ...
               s.orbit.periapsis_altitude / 1000, s.orbit.apoapsis_altitude / 1000, s.orbit.inclination * 180 / pi, s.max_q / 1000];
        exp_ = [r.pos_rmse, r.vel_rmse, r.att_rmse_deg, r.gnss_accepted, r.gnss_rejected, ...
                r.periapsis_km, r.apoapsis_km, r.inclination_deg, r.max_q_kpa];
        tol = 0.0051 * ones(size(exp_)) + 1e-3 * abs(exp_);
        match = all(abs(got - exp_) <= tol);
        ok = ok && match;
        fprintf('R%d  MATLAB pos %.2f/%.2f/%.2f m vel %.3f att %.4f  |  C++ pos %.2f/%.2f/%.2f m vel %.3f att %.4f  | %s\n\n', ...
            p, got(1:5), exp_(1:5), yesno(match));
    end
end
if ok
    fprintf('All results match the C++ reference.\n');
else
    fprintf('Some results differ from the C++ reference (see table).\n');
end
end

function s = yesno(tf)
if tf
    s = 'OK';
else
    s = 'DIFF';
end
end
