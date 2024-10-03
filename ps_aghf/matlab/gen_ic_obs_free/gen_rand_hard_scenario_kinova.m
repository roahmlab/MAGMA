% 1. Generate random initial and final configuration
    % these two must be sufficiently far away in task space
    % should not be in self collision
% 2. Create a line in joint space between q0 and qf
% 3. Generate FK matrix given q0, qf, final time and dt
% 4. Create a collection of collisions:
%   this collection contains the position of joint frames for all time
%   and for each the maximum allowed radius.
% 5. Sample n_obstacles sets until they are not inside of any of the
%   spheres, where the spheres represent 

%%
% NOTE: THIS WAS MADE EXPLICITLY FOR THE KINOVA ARM!
close all;
clc;
clear all;


%% paths

% for spatial FK
addpath(genpath("../../../AGHF_pinnochio"));
%% Parameters
NB = 7;
T = 2.0;
dt = 1e-2;
t = 0 : dt : T;

%% Generate reasonable q0, qf
q_min_ini = zeros(NB, 1);
q_max_ini = ones(NB, 1) .* pi / 2;

q_min_fin = zeros(NB, 1);
q_min_fin(2) = pi/2;
q_max_fin = ones(NB, 1) .* pi / 2;
q_max_fin(2) = pi/2 + 0.4;

q0 = sample_with_lim(q_min_ini, q_max_ini, 1);
qf = sample_with_lim(q_min_fin, q_max_fin, 1);
qf(1) = q0(1) + pi;

%% 
% q0 =    [ 0.2778;
%     1.5039;
%     0.4168;
%     1.4523;
%     0.3515;
%     0.5868;
%     0.1374];
% 
% qf = [    2.5763;
%     0.2837;
%     0.0708;
%     1.1360;
%     0.5458;
%     1.0377;
%     0.6030];

%% Visualize initial and final config

% NOTE: hardcoded for my mac!!
fp_urdf = "../../../AGHF_comparisons/urdfs/kinova-gen3/kinova.urdf";
kinova = importrobot(fp_urdf, "DataFormat", "col");
model = create_model_from_urdf(fp_urdf);

% figure;
% show(kinova, q0);
% figure;
% show(kinova, qf);


%%

%% 2. Create a line in joint space between q0 and qf
q_line = q0 + (qf - q0)/T .* t;

%% % 3. Generate FK matrix given q0, qf, final time and dt
% frame_names = [];
% for ii = 1 : NB
%     frame_names = [frame_names; sprintf("joint_%s", num2str(ii ) ) ];
% end
q_matrix = get_fk_matrix( q_line.', model);

%% 4. Create a collection of collisions:
%   this collection contains the position of joint frames for all time
%   and for each the maximum allowed radius.

% 5. Sample n_obstacles sets until they are not inside of any of the
%   spheres, where the spheres represent 
max_obstacle_radius = 0.12;
n_obstacles = 30;
r_lim = [0.09, 0.09];
x_lim = [-0.5, 0.5];
y_lim = [-0.5, 0.5];
z_lim = [-0.1, 0.5];
% obstacles = generate_random_obstacles(r_lim, n_obstacles, x_lim, y_lim, ...
%     z_lim);
% 
% n_collisions = 0;
% for ii = 1 : n_obstacles
%     obs_center = obstacles(ii,  1 : 3).';
%     obs_radius = obstacles( ii, 4 ).';
%     obs_center = reshape(obs_center, [1, 1, 3]);
%     diff = q_matrix - obs_center;
%     l2_norm = vecnorm( diff, 2, 3 );
%     is_collision = double( any( l2_norm(:) < max_obstacle_radius ) );
%     n_collisions = n_collisions + is_collision;
% 
% end
% 
% fprintf("Number of collisions: %d \n ", n_collisions);
obstacles = sample_until_collision_free(max_obstacle_radius, ...
    n_obstacles, r_lim, x_lim, y_lim, z_lim, q_matrix);


%% Visuzalize scenario
collision_spheres = cell(1, n_obstacles);
for ii = 1 : n_obstacles
    obs_center = obstacles(ii,  1 : 3).';
    obs_radius = obstacles( ii, 4 ).';
    obs_pose = eye(4);
    obs_pose(1 : 3, 4) = obs_center;
    collision_spheres{1, ii} = collisionSphere(obs_radius);
    collision_spheres{1, ii}.Pose = obs_pose;
end

%% 
figure;
show(kinova, q0);
hold on;
for ii = 1 : n_obstacles
    show(collision_spheres{1, ii})
end

%%
figure;
show(kinova, qf);
hold on;
for ii = 1 : n_obstacles
    show(collision_spheres{1, ii})
end

%
% figure;
% show(kinova, q_line(:, 50));
% hold on;
% for ii = 1 : n_obstacles
%     show(collision_spheres{1, ii})
% end

%% Save a test hard scenario
fp_data = "../../../AGHF_comparisons/kinova_hard_obstacles/test_hard.mat";
obs_mat_values = obstacles.';
q_traj = q_line.';
qd_start = zeros(NB, 1);
qd_end = zeros(NB, 1);
% save(fp_data, "obs_mat_values", "q_traj", "qd_start", "qd_end");

    % obs_mat_values: [4×6 double]
    %         q_traj: [200×7 double]
    %         qd_end: [7×1 double]
    %       qd_start: [7×1 double]
%% Helper functions, will move later
function q = sample_with_lim(q_min, q_max, n_samples)
% Input:
% ------
% q_min: (NB, 1)
% q_max: (NB, 1)
% Output:
% -------
% q: (NB, n_samples)
[NB, ~] = size(q_min);

q = q_min + (q_max - q_min) .* rand(NB, n_samples);

end

function obstacles = generate_random_obstacles(r_lim, n_obstacles, ...
    x_lim, y_lim, z_lim)

min_val = [ x_lim(1); y_lim(1); z_lim(1); r_lim(1) ];
max_val = [ x_lim(2); y_lim(2); z_lim(2); r_lim(2) ];

obstacles = min_val + (max_val - min_val) .* rand(4, n_obstacles);
obstacles = obstacles.';

end

function obstacles = sample_until_collision_free(max_obstacle_radius, ...
    n_obstacles, r_lim, x_lim, y_lim, z_lim, q_matrix)
    % Samples different obstacles until it find that it is collision free
    
    n_collisions = 10;
    while( n_collisions > 0)
        obstacles = generate_random_obstacles(r_lim, n_obstacles, x_lim, y_lim, ...
            z_lim);
        
        n_collisions = 0;
        for ii = 1 : n_obstacles
            obs_center = obstacles(ii,  1 : 3).';
            obs_radius = obstacles( ii, 4 ).';
            obs_center = reshape(obs_center, [1, 1, 3]);
            diff = q_matrix - obs_center;
            l2_norm = vecnorm( diff, 2, 3 );
            is_collision = double( any( l2_norm(:) < max_obstacle_radius ) );
            n_collisions = n_collisions + is_collision;
            
        end
        
        fprintf("Number of collisions: %d \n ", n_collisions);
    end

end