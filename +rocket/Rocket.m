classdef Rocket < handle
    % ROCKET  Generic two-stage booster ascent to LEO over a rotating spherical Earth (rocket.h / rocket.cpp).
    %
    % Frame: Launch-Centred Inertial (LCI). Origin at the pad at T+0, axes fixed in inertial space:
    %   X = local vertical (up) at the pad at T+0
    %   Y = downrange, along the launch azimuth
    %   Z = X cross Y  (crossrange, pointing to the LEFT of the flight direction)
    %   Earth centre is at (-R, 0, 0). The Earth spins about its polar axis, which in LCI is
    %   Omega * [sin(lat), cos(lat)cos(az), cos(lat)sin(az)].
    % The vehicle starts with the pad's rotational velocity and drag uses air-relative velocity.
    %
    % Attitude: quaternion q_body_to_LCI = [w; x; y; z]. Body x = thrust axis.
    % Target orbit plane: the LCI X-Y plane.
    % Not modelled: J2, winds, lift, throttling, TVC / structural dynamics, slosh.
    %
    % Flight phases (numbers used in obj.s.phase):
    %   1 Vertical Rise, 2 Pitch Kick, 3 Gravity Turn (S1), 4 MECO / Stage Sep,
    %   5 S2 Closed-Loop Guidance, 6 SECO / Orbit, 7 Cut-off (Suborbital), 8 Impact

    properties (Constant)
        VERTICAL_RISE = 1;
        PITCH_KICK = 2;
        GRAVITY_TURN = 3;
        STAGE_SEPARATION = 4;
        UPPER_STAGE_GUIDANCE = 5;
        ORBIT_COAST = 6;
        BALLISTIC_COAST = 7;
        IMPACT = 8;
        INTEGRATION_STEP = 0.01;          % s, internal RK4 step
        ORBIT_MIN_PERIAPSIS = 100000.0;   % m, below this the vehicle is not "in orbit"
    end

    properties
        params      % struct from rocket.defaultRocketParams
        c           % constants (rocket.constants) plus earth_rate, centre offset
        s           % state struct: r, v, propellant, q, dir_cmd, phase, phase_start, stage, engine_on,
                    %   max_q, max_q_time, body_rate_avg, specific_force_avg
        verbose = true;   % print flight events
        event_log = struct('time', {}, 'phase', {}, 'text', {});   % flight event log ('events' is a reserved word)
    end

    methods
        function obj = Rocket(params)
            if nargin < 1
                params = rocket.defaultRocketParams();
            end
            obj.reset(params);
        end

        function reset(obj, params)
            obj.params = params;
            c = rocket.constants();
            c.earth_rate = rocket.earthRotationVectorLCI(params.launch_latitude, params.launch_azimuth);
            c.offset = [c.EARTH_RADIUS; 0; 0];
            obj.c = c;
            s = struct();
            s.r = zeros(3, 1);
            s.v = rocket.padInertialVelocityLCI(params.launch_latitude, params.launch_azimuth);
            s.propellant = params.stage1.propellant_mass;
            s.q = [1; 0; 0; 0];
            s.dir_cmd = [1; 0; 0];
            s.stage = 1;
            s.engine_on = true;
            s.max_q = 0.0;
            s.max_q_time = 0.0;
            s.phase = rocket.Rocket.VERTICAL_RISE;
            s.phase_start = 0.0;
            s.body_rate_avg = zeros(3, 1);
            [~, ~, ~, f] = derivative(s.r, s.v, s.propellant, [1; 0; 0], stageConstants(s, params, c));
            s.specific_force_avg = util.quatRotate(util.quatConj(s.q), f);
            obj.s = s;
            obj.event_log = struct('time', {}, 'phase', {}, 'text', {});
        end

        function update(obj, time, dt)
            s = obj.s;
            if s.phase == rocket.Rocket.IMPACT
                return;
            end
            P = obj.params;
            c = obj.c;
            num_steps = max(1, round(dt / rocket.Rocket.INTEGRATION_STEP));
            h = dt / num_steps;
            rate_sum = zeros(3, 1);
            force_sum = zeros(3, 1);
            K = [];

            for step = 0:num_steps - 1
                t = time + step * h;
                [s, new_phase] = guidance(s, P, c, t);
                if new_phase
                    obj.s = s;
                    obj.logPhase(t);
                end

                % Rate-limited rotation of the body x axis toward the commanded direction (no roll control)
                omega_lci = zeros(3, 1);
                b = util.quatRotate(s.q, [1; 0; 0]);
                axis = util.cross3(b, s.dir_cmd);
                axis_norm = norm(axis);
                angle = atan2(axis_norm, b' * s.dir_cmd);
                if angle > 1e-9 && axis_norm > 1e-12
                    rate = min(P.attitude_gain * angle, P.max_turn_rate);
                    rate = min(rate, angle / h);
                    axis_n = axis / axis_norm;
                    omega_lci = rate * axis_n;
                    s.q = util.quatNormalize(util.quatMultiply(util.quatFromAxisAngle(rate * h, axis_n), s.q));
                    b = util.quatRotate(s.q, [1; 0; 0]);
                end

                % RK4 translation + propellant (attitude held constant over the step)
                if new_phase || isempty(K)
                    K = stageConstants(s, P, c);
                end
                r0 = s.r; v0 = s.v; p0 = s.propellant;
                [k1r, k1v, k1p] = derivative(r0, v0, p0, b, K);
                [k2r, k2v, k2p] = derivative(r0 + 0.5 * h * k1r, v0 + 0.5 * h * k1v, p0 + 0.5 * h * k1p, b, K);
                [k3r, k3v, k3p] = derivative(r0 + 0.5 * h * k2r, v0 + 0.5 * h * k2v, p0 + 0.5 * h * k2p, b, K);
                [k4r, k4v, k4p] = derivative(r0 + h * k3r, v0 + h * k3v, p0 + h * k3p, b, K);
                s.r = r0 + h / 6.0 * (k1r + 2.0 * k2r + 2.0 * k3r + k4r);
                s.v = v0 + h / 6.0 * (k1v + 2.0 * k2v + 2.0 * k3v + k4v);
                s.propellant = max(0.0, p0 + h / 6.0 * (k1p + 2.0 * k2p + 2.0 * k3p + k4p));

                % IMU truth accumulation (body axes)
                [~, ~, ~, f] = derivative(s.r, s.v, s.propellant, b, K);
                qc = util.quatConj(s.q);
                force_sum = force_sum + util.quatRotate(qc, f);
                rate_sum = rate_sum + util.quatRotate(qc, omega_lci);

                altitude = norm(s.r + c.offset) - c.EARTH_RADIUS;
                vair = s.v - util.cross3(c.earth_rate, s.r + c.offset);
                airspeed = norm(vair);
                q_dyn = 0.5 * atmosphereDensity(altitude, c) * airspeed * airspeed;
                if q_dyn > s.max_q
                    s.max_q = q_dyn;
                    s.max_q_time = t + h;
                end

                if altitude < 0.0 && t > 1.0
                    s.phase = rocket.Rocket.IMPACT;
                    s.phase_start = t + h;
                    s.engine_on = false;
                    s.body_rate_avg = zeros(3, 1);
                    s.specific_force_avg = zeros(3, 1);
                    obj.s = s;
                    obj.logPhase(t + h);
                    return;
                end
            end

            s.body_rate_avg = rate_sum / num_steps;
            s.specific_force_avg = force_sum / num_steps;
            obj.s = s;
        end

        % ---- Truth outputs ----
        function r = getPosition(obj), r = obj.s.r; end                 % LCI (m)
        function v = getVelocity(obj), v = obj.s.v; end                 % LCI inertial (m/s)
        function q = getAttitude(obj), q = obj.s.q; end                 % body -> LCI [w;x;y;z]
        function w = getBodyRate(obj), w = obj.s.body_rate_avg; end      % rad/s, body, averaged over last update
        function f = getSpecificForceBody(obj), f = obj.s.specific_force_avg; end   % m/s^2, body, no gravity
        function a = getAltitude(obj), a = norm(obj.s.r + obj.c.offset) - obj.c.EARTH_RADIUS; end
        function v = getSpeed(obj), v = norm(obj.s.v); end
        function v = getAirspeed(obj), v = norm(airVelocity(obj.s.r, obj.s.v, obj.c)); end
        function m = getMass(obj), m = vehicleMass(obj.s, obj.params, obj.s.propellant); end
        function q = getDynamicPressure(obj)
            v = obj.getAirspeed();
            q = 0.5 * atmosphereDensity(obj.getAltitude(), obj.c) * v * v;
        end
        function m = getMach(obj), m = obj.getAirspeed() / speedOfSound(obj.getAltitude()); end
        function g = getFlightPathAngle(obj), g = flightPathAngle(obj.s, obj.c); end
        function g = getRelativeFlightPathAngle(obj)
            up = (obj.s.r + obj.c.offset) / norm(obj.s.r + obj.c.offset);
            v_rel = airVelocity(obj.s.r, obj.s.v, obj.c);
            if norm(v_rel) < 1e-6
                g = pi / 2;
            else
                g = asin(clampv((v_rel / norm(v_rel))' * up, -1.0, 1.0));
            end
        end
        function p = getPadPosition(obj, time)
            w = obj.c.earth_rate;
            p = util.axisAngleRotm(norm(w) * time, w / norm(w)) * obj.c.offset - obj.c.offset;
        end
        function a = getPitchFromVertical(obj)
            up = (obj.s.r + obj.c.offset) / norm(obj.s.r + obj.c.offset);
            a = acos(clampv(util.quatRotate(obj.s.q, [1; 0; 0])' * up, -1.0, 1.0));
        end
        function o = getOrbit(obj), o = orbitElements(obj.s, obj.c); end
        function q = getMaxDynamicPressure(obj), q = obj.s.max_q; end
        function n = getPhaseName(obj), n = rocket.Rocket.phaseName(obj.s.phase); end
        function p = getPhase(obj), p = obj.s.phase; end
        function tf = hasImpacted(obj), tf = obj.s.phase == rocket.Rocket.IMPACT; end
        function tf = isThrusting(obj), tf = obj.s.engine_on && obj.s.propellant > 0.0; end
        function tf = isFullStack(obj), tf = obj.s.stage == 1; end
    end

    methods (Static)
        function n = phaseName(phase)
            names = {'Vertical Rise', 'Pitch Kick', 'Gravity Turn (S1)', 'MECO / Stage Sep', ...
                     'S2 Closed-Loop Guidance', 'SECO / Orbit', 'Cut-off (Suborbital)', 'Impact'};
            n = names{phase};
        end
        function rho = atmosphereDensityAt(altitude)
            % Exponential atmosphere density (kg/m^3)
            rho = atmosphereDensity(altitude, rocket.constants());
        end
        function p = atmospherePressureAt(altitude)
            % Exponential atmosphere pressure (Pa)
            p = atmospherePressure(altitude, rocket.constants());
        end
    end

    methods (Access = private)
        function logPhase(obj, time)
            s = obj.s;
            line1 = sprintf('Rocket: T+%6.1f s  %-24s alt %7.1f km  speed %6.0f m/s  FPA %5.1f deg  crossrange %7.2f km  mass %6.1f t', ...
                time, rocket.Rocket.phaseName(s.phase), obj.getAltitude() / 1000.0, obj.getSpeed(), ...
                obj.getFlightPathAngle() * 180.0 / pi, s.r(3) / 1000.0, obj.getMass() / 1000.0);
            text = {line1};
            if s.phase == rocket.Rocket.STAGE_SEPARATION
                text{end + 1} = sprintf('Rocket:          Max-Q was %.1f kPa at T+%.1f s', s.max_q / 1000.0, s.max_q_time);
            end
            if s.phase == rocket.Rocket.ORBIT_COAST || s.phase == rocket.Rocket.BALLISTIC_COAST
                o = obj.getOrbit();
                text{end + 1} = sprintf('Rocket:          Orbit %.1f x %.1f km, inclination %.2f deg, upper stage propellant remaining %.1f t', ...
                    o.periapsis_altitude / 1000.0, o.apoapsis_altitude / 1000.0, o.inclination * 180.0 / pi, s.propellant / 1000.0);
            end
            obj.event_log(end + 1) = struct('time', time, 'phase', s.phase, 'text', strjoin(text, sprintf('\n')));
            if obj.verbose
                fprintf('%s\n', text{:});
            end
        end
    end
end

% ----------------------------------------------------------------------------------- %
% Local functions (kept outside the class for speed: they work on plain structs/vectors)

function v = clampv(v, lo, hi)
v = max(lo, min(hi, v));
end

function rho = atmosphereDensity(altitude, c)
rho = c.SEA_LEVEL_DENSITY * exp(-max(altitude, 0.0) / c.DENSITY_SCALE_HEIGHT);
end

function p = atmospherePressure(altitude, c)
p = c.SEA_LEVEL_PRESSURE * exp(-max(altitude, 0.0) / c.PRESSURE_SCALE_HEIGHT);
end

function a = speedOfSound(altitude)
% ISA troposphere lapse rate, isothermal above 11 km (adequate for the drag-relevant region)
if altitude < 11000.0
    temperature = 288.15 - 0.0065 * max(altitude, 0.0);
else
    temperature = 216.65;
end
a = sqrt(1.4 * 287.05 * temperature);
end

function cd = dragCoefficient(mach)
% Generic slender launch vehicle: ~0.27 subsonic, transonic peak ~0.5 near Mach 1.2
z = (mach - 1.2) / 0.45;
cd = 0.27 + 0.23 * exp(-z * z);
end

function va = airVelocity(r, v, c)
va = v - util.cross3(c.earth_rate, r + c.offset);
end

function st = activeStage(s, P)
if s.stage == 1
    st = P.stage1;
else
    st = P.stage2;
end
end

function m = vehicleMass(s, P, propellant)
% attachedMassExcludingActivePropellant() + propellant
if s.stage == 1
    m = P.payload_mass + P.stage2.dry_mass + P.stage2.propellant_mass + P.stage1.dry_mass;
else
    m = P.payload_mass + P.stage2.dry_mass;
end
m = m + max(propellant, 0.0);
end

function T = thrustNow(s, P, c, altitude)
st = activeStage(s, P);
thrust_sl = st.thrust_vac * st.isp_sl / st.isp_vac;
T = st.thrust_vac - (st.thrust_vac - thrust_sl) * atmospherePressure(altitude, c) / c.SEA_LEVEL_PRESSURE;
end

function mdot = massFlowNow(s, P, c)
st = activeStage(s, P);
mdot = st.thrust_vac / (st.isp_vac * c.G0);
end

function K = stageConstants(s, P, c)
% Pre-computes everything the equations of motion need for the current stage / engine state, so the
% inner RK4 loop does not have to look it up (the values are the same as thrustNow(), massFlowNow(), ...).
st = activeStage(s, P);
K = struct();
K.R = c.EARTH_RADIUS;
K.mu = c.EARTH_MU;
K.w = c.earth_rate;
K.rho0 = c.SEA_LEVEL_DENSITY;
K.Hrho = c.DENSITY_SCALE_HEIGHT;
K.Hp = c.PRESSURE_SCALE_HEIGHT;
K.area = P.reference_area;
K.base_mass = vehicleMass(s, P, 0.0);
K.engine_on = s.engine_on;
K.thrust_vac = st.thrust_vac;
K.thrust_loss = st.thrust_vac - st.thrust_vac * st.isp_sl / st.isp_vac;   % thrust_vac - thrust_sl
K.mdot = st.thrust_vac / (st.isp_vac * c.G0);
end

function [dr, dv, dprop, f] = derivative(r, v, propellant, body_axis, K)
% Equations of motion (attitude held constant over an integration step). f = specific force (LCI).
% Same model as Rocket::computeDerivative(): inverse-square gravity, exponential atmosphere,
% Mach-dependent drag on the air-relative velocity, pressure-dependent thrust along the body x axis.
rc = [r(1) + K.R; r(2); r(3)];
rn = sqrt(rc(1) * rc(1) + rc(2) * rc(2) + rc(3) * rc(3));
altitude = rn - K.R;
mass = K.base_mass + max(propellant, 0.0);
gravity = (-K.mu / (rn * rn * rn)) * rc;

w = K.w;
v_air = v - [w(2) * rc(3) - w(3) * rc(2); w(3) * rc(1) - w(1) * rc(3); w(1) * rc(2) - w(2) * rc(1)];
airspeed = sqrt(v_air(1) * v_air(1) + v_air(2) * v_air(2) + v_air(3) * v_air(3));
alt0 = max(altitude, 0.0);
if airspeed > 1e-6
    if altitude < 11000.0
        temperature = 288.15 - 0.0065 * alt0;
    else
        temperature = 216.65;
    end
    mach = airspeed / sqrt(1.4 * 287.05 * temperature);
    z = (mach - 1.2) / 0.45;
    cd = 0.27 + 0.23 * exp(-z * z);
    drag_mag = 0.5 * (K.rho0 * exp(-alt0 / K.Hrho)) * airspeed * airspeed * cd * K.area;
    drag = (-drag_mag) * v_air / airspeed;
else
    drag = zeros(3, 1);
end

if K.engine_on && propellant > 0.0
    thrust = K.thrust_vac - K.thrust_loss * exp(-alt0 / K.Hp);
    mdot = K.mdot;
else
    thrust = 0.0;
    mdot = 0.0;
end

f = (thrust * body_axis + drag) / mass;
dr = v;
dv = f + gravity;
dprop = -mdot;
end

function g = flightPathAngle(s, c)
up = (s.r + c.offset) / norm(s.r + c.offset);
v = norm(s.v);
if v < 1e-6
    g = pi / 2;
else
    g = asin(clampv(s.v' * up / v, -1.0, 1.0));
end
end

function o = orbitElements(s, c)
r_centre = s.r + c.offset;
r = norm(r_centre);
energy = 0.5 * (s.v' * s.v) - c.EARTH_MU / r;
h = util.cross3(r_centre, s.v);
o = struct();
o.inclination = acos(clampv((h / norm(h))' * (c.earth_rate / norm(c.earth_rate)), -1.0, 1.0));
if energy >= 0.0
    o.bound = false;
    o.apoapsis_altitude = Inf;
    o.periapsis_altitude = Inf;
    return;
end
a = -c.EARTH_MU / (2.0 * energy);
e = sqrt(max(0.0, 1.0 + 2.0 * energy * (h' * h) / (c.EARTH_MU * c.EARTH_MU)));
o.bound = true;
o.apoapsis_altitude = a * (1.0 + e) - c.EARTH_RADIUS;
o.periapsis_altitude = a * (1.0 - e) - c.EARTH_RADIUS;
end

function [s, new_phase] = guidance(s, P, c, time)
% Stage 1: vertical rise -> pitch kick toward the launch azimuth -> zero aerodynamic angle-of-attack
%          gravity turn (body follows the AIR-relative velocity) until depletion.
% Stage 2: explicit closed-loop steering (a simplified relative of PEG): radial and out-of-plane
%          acceleration commands that reach the target altitude / orbit plane with zero rate at
%          cut-off; the remaining thrust goes along the in-plane horizontal. Cut-off at circular speed.
new_phase = false;
TARGET_PLANE_NORMAL = [0; 0; 1];
r_centre = s.r + c.offset;
r = norm(r_centre);
up = r_centre / r;
downrange = util.cross3(TARGET_PLANE_NORMAL, up);
downrange = downrange / norm(downrange);
v_air = s.v - util.cross3(c.earth_rate, r_centre);

switch s.phase
    case 1  % VerticalRise
        s.dir_cmd = up;
        if norm(v_air) > P.pitch_kick_speed
            [s, new_phase] = setPhase(s, 2, time);
        end

    case 2  % PitchKick
        % Kick along the Earth-relative launch azimuth:
        %   tan(A_rel) = (v_orbit sin(A) - v_equator cos(lat)) / (v_orbit cos(A))
        A = P.launch_azimuth;
        v_orbit = sqrt(c.EARTH_MU / (c.EARTH_RADIUS + P.target_altitude));
        v_pad = c.EARTH_ROTATION_RATE * c.EARTH_RADIUS * cos(P.launch_latitude);
        heading_offset = atan2(v_orbit * sin(A) - v_pad, v_orbit * cos(A)) - A;   % A_rel - A
        % Smaller azimuth = rotate toward +Z (left of the target heading)
        kick_heading = cos(heading_offset) * downrange - sin(heading_offset) * TARGET_PLANE_NORMAL;
        s.dir_cmd = cos(P.pitch_kick_angle) * up + sin(P.pitch_kick_angle) * kick_heading;
        flight_angle_from_vertical = acos(clampv((v_air / norm(v_air))' * up, -1.0, 1.0));
        if flight_angle_from_vertical >= P.pitch_kick_angle || time - s.phase_start > 20.0
            [s, new_phase] = setPhase(s, 3, time);
        end

    case 3  % GravityTurn
        s.dir_cmd = v_air / norm(v_air);
        if s.propellant <= 0.0
            s.engine_on = false;
            [s, new_phase] = setPhase(s, 4, time);   % MECO
        end

    case 4  % StageSeparation
        s.dir_cmd = s.v / norm(s.v);
        if time - s.phase_start >= P.staging_coast_time
            s.stage = 2;
            s.propellant = P.stage2.propellant_mass;
            s.engine_on = true;
            [s, new_phase] = setPhase(s, 5, time);
        end

    case 5  % UpperStageGuidance
        v_r = s.v' * up;
        v_h = s.v' * downrange;
        v_n = s.v' * TARGET_PLANE_NORMAL;
        out_of_plane = r_centre' * TARGET_PLANE_NORMAL;
        v_circ = sqrt(c.EARTH_MU / r);
        mass = vehicleMass(s, P, s.propellant);
        accel_thrust = thrustNow(s, P, c, r - c.EARTH_RADIUS) / mass;

        st = activeStage(s, P);
        exhaust_velocity = st.isp_vac * c.G0;
        dv_remaining = sqrt(max(v_circ - v_h, 0.0) ^ 2 + v_n * v_n);
        t_go = mass / massFlowNow(s, P, c) * (1.0 - exp(-dv_remaining / exhaust_velocity));
        t_go = max(t_go, P.guidance_min_time_to_go);

        net_gravity = c.EARTH_MU / (r * r) - v_h * v_h / r;
        dh = P.target_altitude - (r - c.EARTH_RADIUS);
        radial_cmd = net_gravity + 6.0 * dh / (t_go * t_go) - 4.0 * v_r / t_go;
        % (+ mu*z/r^3 cancels gravity's pull back toward the plane, which the linear law doesn't model)
        normal_cmd = -6.0 * out_of_plane / (t_go * t_go) - 4.0 * v_n / t_go + c.EARTH_MU * out_of_plane / (r * r * r);

        s_r = clampv(radial_cmd / accel_thrust, -0.7, 0.95);
        s_n = clampv(normal_cmd / accel_thrust, -0.5, 0.5);
        s_h = sqrt(max(0.0, 1.0 - s_r * s_r - s_n * s_n));
        d = s_r * up + s_n * TARGET_PLANE_NORMAL + s_h * downrange;
        s.dir_cmd = d / norm(d);

        if v_h >= v_circ || s.propellant <= 0.0
            s.engine_on = false;   % SECO (or depletion)
            o = orbitElements(s, c);
            if o.bound && o.periapsis_altitude > rocket.Rocket.ORBIT_MIN_PERIAPSIS
                [s, new_phase] = setPhase(s, 6, time);
            else
                [s, new_phase] = setPhase(s, 7, time);
            end
        end

    case {6, 7}  % OrbitCoast / BallisticCoast: hold prograde
        s.dir_cmd = s.v / norm(s.v);

    otherwise  % Impact
end
end

function [s, changed] = setPhase(s, phase, time)
s.phase = phase;
s.phase_start = time;
changed = true;
end
