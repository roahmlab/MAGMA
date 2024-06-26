% Given a robot, joint values(q) at specific time and sphere obstacles,
% determine if the FK of the joint is collision free. If it is not, modify
% the joint values for all time such that the trajectory is collision
% free.
% NOTE: It is assume that the pose at t=t0 and t=tf is collision free as we
% are not allowed to modify the configuration at these times.

%% 
close all;
clear all;
clc;

%% Paths
addpath('../../../AGHF_comparisons/urdfs/');
addpath(genpath('../../../AGHF_pinnochio/differentiate'))
% addpath('../../../AGHF_pinnochio/differentiate/pinocchio')
% addpath('../../../AGHF_pinnochio/differentiate/matlab/helper_functions/')
% addpath(genpath('../../../../DRD/spatial_v2/'))
%% Initialization
fp_urdf = "../../../AGHF_comparisons/urdfs/kinova.urdf";
N = 11; % degree of polynomial
NB = 7; % number of bodies

% load robot
robot = importrobot(fp_urdf);
robot.DataFormat = 'col';
model = create_model_from_urdf(fp_urdf);

% create a straight line initial condition
q0 = [0, 0.5, 0, -0.5, 0, 0, 0].';
qf = [0, -0.5, 0, 0.5, 0, 0, 0].';
x0 = [ q0; zeros(NB, 1) ]; % first NB are positions, next NB are speed
xf = [ qf; zeros(NB, 1) ];
% q0 = x0( 1 : NB );
% qf = xf( 1 : NB );

% create chebnodes
chebnodes = (cos( pi * (0:N)/N))'; % time 1 is the first point and time -1 is the last point
n_times = length(chebnodes);

% create straight line between initial condition and final condition
init_q = interp1( [-1, 1], [qf, q0].', chebnodes );

% Obstacles, each column is (x, y, z, R)
% obs_mat_values = [-0.0117, -0.3261;
%                   -0.2104, -0.4211; 
%                   0.2848, 0.4035; 
%                   0.05, 0.05];

obs_mat_values = [[0, 0, 0.9, 0.1]
             [0, -0.3, 0.9, 0.1]
             [0, -0.6, 0.9, 0.1]
             [0, 0.3, 0.9, 0.1]
             [0, 0.6, 0.9, 0.1]].';


n_obstacles = size( obs_mat_values, 2);

%% Do FK for all joints for all time
pos_fk_sto = zeros( n_times, NB, 3);

for ii = 1 : model.NB
    for jj = 1 : n_times
        [~, pos_fk_sto(jj, ii, :)] = spatialForwardKinematics(model, init_q(jj, :), ii, 0);
    end
end

%% Obtain solution for all joints
scaling = 2.5;
ik_parameters = struct("MaxIterations", 1e6, "EnforceJointLimits", true, "SolutionTolerance", 1e-5, "MaxTime", 5 );

[n_pos_fk_sto, q_sto, after_check_sto] = solve_for_trajectory(obs_mat_values, pos_fk_sto, init_q, ik_parameters, robot, model, scaling);

%% Plot before and after for `idx_time`
idx_time = 1;
plot_two_configs(squeeze( pos_fk_sto(idx_time, :, :) ), squeeze( n_pos_fk_sto(idx_time, :, :) ), obs_mat_values );










































