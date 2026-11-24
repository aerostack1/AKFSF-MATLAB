function ok = verify_all()
% VERIFY_ALL  Run the rocket profiles R1-R4 headless and compare with the original C++ results
% (tests/cpp_reference.m).
%
% The port draws the same random numbers as the C++ build (util.MT19937 + libstdc++ distributions),
% so results should agree to the printed precision.
ref = cpp_reference();
ok = true;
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
