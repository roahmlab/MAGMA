close all; clear; clc;

urdf_filename = 'iiwa14.urdf';

% make sure this is global path
urdf_filename = which(urdf_filename);

% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_filename);

% unfortunately, pinocchio currently does not support the following properties
if isfield(model, 'transmissionInertia')
    model = rmfield(model, 'transmissionInertia');
end
if isfield(model, 'damping')
    model = rmfield(model, 'damping');
end
if isfield(model, 'friction')
    model = rmfield(model, 'friction');
end

% choose N random configurations
N = 10000;
q = rand(model.NB, N);
qd = rand(model.NB, N);
tau = rand(model.NB, N);

% evaluate in Matlab
tic;
qdd_matlab = zeros(model.NB, N);
for i = 1:N
    qdd_matlab(:,i) = FDab(model, q(:,i), qd(:,i), tau(:,i));
end
matlab_run_time = toc;
matlab_run_time = matlab_run_time / N;

fprintf('average run time of FDab in Matlab: %f ms\n', matlab_run_time * 1000);

% evaluate in pinocchio cpp
tic;
qdd_pinocchio = differentiate_FDab_mex(urdf_filename, q, qd, tau);
pinocchio_run_time = toc;
pinocchio_run_time = pinocchio_run_time / N;

fprintf('average run time of FDab in Pinocchio: %f ms\n', pinocchio_run_time * 1000);

% evaluate in pinocchio openmp parallel cpp
tic;
qdd_pinocchio = differentiate_FDab_parallel_mex(urdf_filename, q, qd, tau);
pinocchio_parallel_run_time = toc;
pinocchio_parallel_run_time = pinocchio_parallel_run_time / N;

fprintf('average run time of FDab in Pinocchio + openmp parallelization: %f ms\n', pinocchio_parallel_run_time * 1000);