close all; clear; clc;

urdf_filename = 'digit-v3-armfixed.urdf';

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
N = 10;
q = rand(model.NB, N);
qd = rand(model.NB, N);
qdd = rand(model.NB, N);
tau = rand(model.NB, N);

%% inertia matrix
% evaluate in Matlab
tic
H_matlab = HandC(model, q(:,1), qd(:,1));
toc
tic
% evaluate in pinocchio cpp
H_pinocchio = inertia_matrix_mex(urdf_filename, q(:,1));
toc
% compare the difference
disp('inertia matrix difference:');
disp(H_matlab - H_pinocchio);

%% FDab
% evaluate in Matlab
qdd_matlab = zeros(model.NB, N);
tic
for i = 1:N
    qdd_matlab(:,i) = FDab(model, q(:,i), qd(:,i), tau(:,i));
end
toc

tic
% evaluate in pinocchio cpp
qdd_pinocchio = differentiate_FDab_mex(urdf_filename, q, qd, tau);
% qdd_pinocchio = differentiate_FDab_parallel_mex(urdf_filename, q, qd, tau);

toc
% compare the difference
disp('FDab difference:');
disp(qdd_matlab - qdd_pinocchio);

%% rnea
% evaluate in Matlab
tau_matlab = zeros(model.NB, N);
for i = 1:N
    tau_matlab(:,i) = ID(model, q(:,i), qd(:,i), qdd(:,i));
end

% evaluate in pinocchio cpp
tau_pinocchio = differentiate_rnea_mex(urdf_filename, q, qd, qdd);
% tau_pinocchio = differentiate_rnea_parallel_mex(urdf_filename, q, qd, qdd);

% compare the difference
disp('rnea difference:');
disp(tau_matlab - tau_pinocchio);

%% centroidal (the matlab version is currently wrong)
% evaluate in Matlab
hg_matlab = zeros(6, N);
for i = 1:N
    hg_matlab(:,i) = differentiate_CMM(model, q(:,i), qd(:,i));
end

% evaluate in pinocchio cpp
hg_pinocchio = differentiate_centroidal_mex(urdf_filename, q, qd, qdd);
% hg_pinocchio = differentiate_centroidal_parallel_mex(urdf_filename, q, qd, qdd);

% compare the difference
disp('centroidal angular momentum difference:');
disp((hg_matlab(1:3,:) - hg_pinocchio(4:6,:))); % angular momentum

disp('centroidal linear momentum difference:');
disp(hg_matlab(4:6,:) - hg_pinocchio(1:3,:)); % linear momentum