function setup_akfsf()
% SETUP_AKFSF  Add the project to the path (run once per session, or call from startup.m).
root = fileparts(mfilename('fullpath'));
addpath(root);
addpath(fullfile(root, 'tests'));
fprintf('Rocket navigation project added to the path: %s\n', root);
fprintf('  Rocket:  run_rocket_sim(profile)        e.g. run_rocket_sim(2)\n');
fprintf('           run_rocket_headless(1:4)\n');
fprintf('  Quantum: quantum_imu_test               before / after quantum sensing study\n');
end
