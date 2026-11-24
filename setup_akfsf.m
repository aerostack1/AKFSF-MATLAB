function setup_akfsf()
% SETUP_AKFSF  Add the AKFSF MATLAB project to the path (run once per session, or call from startup.m).
root = fileparts(mfilename('fullpath'));
addpath(root);
addpath(fullfile(root, 'tests'));
fprintf('AKFSF MATLAB project added to the path: %s\n', root);
fprintf('  Car:    run_car_sim(profile, filter)   e.g. run_car_sim(5, ''ekf_answer'')\n');
fprintf('  Rocket: run_rocket_sim(profile)        e.g. run_rocket_sim(1)\n');
fprintf('          run_rocket_headless(1:4)\n');
end
