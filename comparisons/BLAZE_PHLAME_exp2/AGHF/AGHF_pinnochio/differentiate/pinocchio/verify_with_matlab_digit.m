close all; clear; clc;

urdf_filename = 'digit-v3-armfixed-floatingbase-springfixed.urdf';
% urdf_filename = 'digit-v3-armfixed.urdf';

% make sure this is global path
urdf_filename = which(urdf_filename);

% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_filename);
% model = create_model_from_urdf(urdf_filename, 'Rx', true);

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

% same as digit-v3.xml
model.gravity = [0;0;-9.806];

% robot = createStandingDigit;
robot = createStandingFixedSpringDigit;
% robot = createFloatingBaseDigit;
robot = filter_Xtree_zero(robot);
if isfield(robot, 'transmissionInertia')
    robot = rmfield(robot, 'transmissionInertia');
end
if isfield(robot, 'damping')
    robot = rmfield(robot, 'damping');
end
if isfield(robot, 'friction')
    robot = rmfield(robot, 'friction');
end

q = rand(model.NB, 1);
qd = rand(model.NB, 1);
qdd = rand(model.NB, 1);

[~, joint_map] = reorder_inertia_matrix(robot, model, zeros(model.NB, model.NB));

%% inertia matrix
% evaluate in Matlab
[H_matlab, C_matlab] = HandC(model, q(joint_map), qd(joint_map));

% evaluate with MuJoCo model
[H_mujoco, C_mujoco] = HandC(robot, q, qd);
H_mujoco = reorder_inertia_matrix(robot, model, H_mujoco);
C_mujoco = C_mujoco(joint_map);

% evaluate in pinocchio cpp
% H_pinocchio = inertia_matrix_mex(urdf_filename, q(joint_map));

% compare the difference
disp('inertia matrix difference:');
disp(H_matlab - H_mujoco);

disp('Coriolis vector difference:');
disp(C_matlab - C_mujoco);

%% rnea
% evaluate in Matlab
tau_matlab = ID(model, q(joint_map), qd(joint_map), qdd(joint_map));

% evaluate with MuJoCo model
tau_mujoco = ID(robot, q, qd, qdd);
tau_mujoco = tau_mujoco(joint_map);

% evaluate in pinocchio cpp
% tau_pinocchio = differentiate_rnea_mex(urdf_filename, q, qd, qdd);

% compare the difference
disp('rnea difference:');
disp(tau_matlab - tau_mujoco);
