function ref = cpp_reference()
% CPP_REFERENCE  Results of the original C++ code (GCC 15 / libstdc++, Eigen, built from the
% project sources) used by verify_all to check the MATLAB port.
%   ref.car: rows of {filter, profile, x_rmse, y_rmse, heading_rmse_deg, velocity_rmse}
%   ref.rocket(k): AKFSF-Rocket-Headless k output
ref = struct();
ref.car = {
    'lkf_answer', 1, 1.107, 1.319, 4.712, 0.594;
    'lkf_answer', 2, 1.106, 1.299, 13.098, 0.565;
    'lkf_answer', 3, 7.167, 22.292, 69.714, 1.435;
    'lkf_answer', 4, 5.602, 20.064, 65.443, 1.940;
    'lkf_answer', 5, 1.107, 1.319, 4.712, 0.594;
    'lkf_answer', 6, 1.106, 1.299, 13.098, 0.565;
    'lkf_answer', 7, 7.167, 22.292, 69.714, 1.435;
    'lkf_answer', 8, 5.602, 20.064, 65.443, 1.940;
    'lkf_answer', 9, 152.738, 156.440, 89.933, 5.726;
    'lkf_answer', 0, 152.738, 156.440, 89.933, 5.726;
    'ekf_answer', 1, 1.844, 1.882, 9.425, 0.730;
    'ekf_answer', 2, 1.550, 1.852, 178.046, 9.912;
    'ekf_answer', 3, 1.634, 1.778, 9.443, 0.711;
    'ekf_answer', 4, 1.399, 2.138, 7.583, 0.841;
    'ekf_answer', 5, 0.266, 0.275, 0.072, 0.246;
    'ekf_answer', 6, 0.267, 0.292, 0.377, 0.283;
    'ekf_answer', 7, 0.142, 0.189, 0.071, 0.230;
    'ekf_answer', 8, 0.188, 0.248, 0.056, 0.354;
    'ekf_answer', 9, 61.072, 70.444, 96.692, 12.504;
    'ekf_answer', 0, 146.236, 148.742, 108.505, 11.663;
    'ukf_answer', 1, 1.853, 1.892, 9.822, 0.728;
    'ukf_answer', 2, 1.557, 1.841, 178.152, 9.951;
    'ukf_answer', 3, 1.679, 1.793, 9.844, 0.710;
    'ukf_answer', 4, 1.376, 2.160, 7.578, 0.836;
    'ukf_answer', 5, 0.266, 0.275, 0.071, 0.246;
    'ukf_answer', 6, 0.429, 0.596, 6.077, 1.051;
    'ukf_answer', 7, 0.142, 0.189, 0.070, 0.230;
    'ukf_answer', 8, 0.188, 0.249, 0.056, 0.354;
    'ukf_answer', 9, 62.590, 70.815, 96.765, 11.218;
    'ukf_answer', 0, 152.604, 149.936, 99.025, 14.535;
    };
ref.rocket(1) = struct('pos_rmse', [2.08 1.54 2.25], 'vel_rmse', 0.436, 'att_rmse_deg', 0.7998, 'gnss_accepted', 650, 'gnss_rejected', 0, 'periapsis_km', 198.5, 'apoapsis_km', 202.0, 'inclination_deg', 28.50, 'max_q_kpa', 40.7);
ref.rocket(2) = struct('pos_rmse', [587.17 82.64 3399.86], 'vel_rmse', 13.627, 'att_rmse_deg', 1.5211, 'gnss_accepted', 76, 'gnss_rejected', 0, 'periapsis_km', 198.5, 'apoapsis_km', 202.0, 'inclination_deg', 28.50, 'max_q_kpa', 40.7);
ref.rocket(3) = struct('pos_rmse', [3.16 3.04 4.66], 'vel_rmse', 0.718, 'att_rmse_deg', 0.7236, 'gnss_accepted', 611, 'gnss_rejected', 39, 'periapsis_km', 198.5, 'apoapsis_km', 202.0, 'inclination_deg', 28.50, 'max_q_kpa', 40.7);
ref.rocket(4) = struct('pos_rmse', [451.23 446.40 2137.21], 'vel_rmse', 8.957, 'att_rmse_deg', 1.1854, 'gnss_accepted', 76, 'gnss_rejected', 0, 'periapsis_km', 198.2, 'apoapsis_km', 202.3, 'inclination_deg', 51.60, 'max_q_kpa', 40.5);
end
