function ref = cpp_reference()
% CPP_REFERENCE  Results of the original C++ code (GCC 15 / libstdc++, Eigen, built from the
% project sources) used by verify_all to check the MATLAB port.
%   ref.rocket(k): AKFSF-Rocket-Headless k output
ref = struct();
ref.rocket(1) = struct('pos_rmse', [2.08 1.54 2.25], 'vel_rmse', 0.436, 'att_rmse_deg', 0.7998, 'gnss_accepted', 650, 'gnss_rejected', 0, 'periapsis_km', 198.5, 'apoapsis_km', 202.0, 'inclination_deg', 28.50, 'max_q_kpa', 40.7);
ref.rocket(2) = struct('pos_rmse', [587.17 82.64 3399.86], 'vel_rmse', 13.627, 'att_rmse_deg', 1.5211, 'gnss_accepted', 76, 'gnss_rejected', 0, 'periapsis_km', 198.5, 'apoapsis_km', 202.0, 'inclination_deg', 28.50, 'max_q_kpa', 40.7);
ref.rocket(3) = struct('pos_rmse', [3.16 3.04 4.66], 'vel_rmse', 0.718, 'att_rmse_deg', 0.7236, 'gnss_accepted', 611, 'gnss_rejected', 39, 'periapsis_km', 198.5, 'apoapsis_km', 202.0, 'inclination_deg', 28.50, 'max_q_kpa', 40.7);
ref.rocket(4) = struct('pos_rmse', [451.23 446.40 2137.21], 'vel_rmse', 8.957, 'att_rmse_deg', 1.1854, 'gnss_accepted', 76, 'gnss_rejected', 0, 'periapsis_km', 198.2, 'apoapsis_km', 202.3, 'inclination_deg', 51.60, 'max_q_kpa', 40.5);
end
