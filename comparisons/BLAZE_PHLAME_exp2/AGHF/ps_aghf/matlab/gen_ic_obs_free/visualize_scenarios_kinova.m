% NOTE: THIS WAS MADE EXPLICITLY FOR THE KINOVA ARM!
close all;
clc;
clear all;

%% paths

% for spatial FK
addpath(genpath("../../../AGHF_pinnochio"));


%% Parameters
fp_urdf = "../../../AGHF_comparisons/urdfs/kinova-gen3/kinova.urdf";
kinova = importrobot(fp_urdf, "DataFormat", "col");
model = create_model_from_urdf(fp_urdf);

ii = 1;
fp_data = "../../../AGHF_comparisons/kinova_hard_obstacles/test_easy_" ...
        + num2str(ii) + ".mat";

data = load(fp_data);
obstacles = data.obs_mat_values.';
n_obstacles = size(obstacles, 1);
q_traj = data.q_traj;

q0 = q_traj(1, :).';
qf = q_traj(end, :).';

collision_spheres = cell(1, n_obstacles);
for jj = 1 : n_obstacles
    obs_center = obstacles(jj,  1 : 3).';
    obs_radius = obstacles( jj, 4 ).';
    obs_pose = eye(4);
    obs_pose(1 : 3, 4) = obs_center;
    collision_spheres{1, jj} = collisionSphere(obs_radius);
    collision_spheres{1, jj}.Pose = obs_pose;
end

figure;
show(kinova, q0);
hold on;
for jj = 1 : n_obstacles
    show(collision_spheres{1, jj})
end

figure;
show(kinova, qf);
hold on;
for jj = 1 : n_obstacles
    show(collision_spheres{1, jj})
end