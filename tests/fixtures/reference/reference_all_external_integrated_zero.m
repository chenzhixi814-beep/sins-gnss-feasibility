% PSINS trajectory reference for all_external / integrated / zero.
% This demo only configures the trajectory. Position integration and IMU
% generation are performed by the original PSINS trjsegment/trjsimu code.

glvs

ts = 1/200;
avp0 = [[0;0;0]; [0;0;0]; [30*glv.deg;120*glv.deg;9000]];
xxx = [];

seg = trjsegment(xxx, 'init',         0);

% One sample of stationary all-external alignment.
seg = trjsegment(seg, 'uniform',      ts);

% Navigation profile. PSINS owns all trajectory and IMU calculations.
seg = trjsegment(seg, 'accelerate',   10, xxx, 10*9.7803267714);
seg = trjsegment(seg, 'climb',        15, 2, xxx, 0);
seg = trjsegment(seg, 'uniform',      220);
seg = trjsegment(seg, '8turn', [], 1, [], 10);
seg = trjsegment(seg, 'descent',      15, 2, xxx, 0);
seg = trjsegment(seg, 'deaccelerate', 10, xxx, 10*9.7803267714);

trj = trjsimu(avp0, seg.wat, ts, 1);

script_path = [mfilename('fullpath'), '.m'];
output_dir = fullfile(fileparts(script_path), 'reference');
if ~exist(output_dir, 'dir')
    mkdir(output_dir);
end

save(fullfile(output_dir, 'reference_all_external_integrated_zero.mat'), 'trj');
writematrix(trj.avp, fullfile(output_dir, 'reference_truth_avp.csv'), ...
    'Delimiter', 'tab');
writematrix(trj.imu, fullfile(output_dir, 'reference_imu.csv'), ...
    'Delimiter', 'tab');
copyfile(script_path, fullfile(output_dir, ...
    'reference_all_external_integrated_zero.m'));

fprintf('Reference generated in: %s\n', output_dir);
fprintf('Rows: AVP=%d, IMU=%d\n', size(trj.avp,1), size(trj.imu,1));

insplot(trj.avp);
imuplot(trj.imu);
