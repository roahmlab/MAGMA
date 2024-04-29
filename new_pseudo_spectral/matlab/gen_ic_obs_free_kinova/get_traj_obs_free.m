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

%% Initialization
fp_urdf = "../../../AGHF_comparisons/urdfs/kinova.urdf";
N = 11; % degree of polynomial
NB = 7; % number of bodies

% load robot
robot = importrobot(fp_urdf);
robot.DataFormat = 'col';
model = create_model_from_urdf(fp_urdf);

% create a straight line initial condition
x0 = [ pi/2 * ones(NB, 1); zeros(NB, 1) ]; % first NB are positions, next NB are speed
xf = zeros(NB * 2, 1);
q0 = x0( 1 : NB );
qf = xf( 1 : NB );

% create chebnodes
chebnodes = (cos( pi * (0:N)/N))'; % time 1 is the first point and time -1 is the last point
n_times = length(chebnodes);

% create straight line between initial condition and final condition
init_q = interp1( [-1, 1], [qf, q0].', chebnodes );

% Obstacles, each column is (x, y, z, R)
obs_mat_values = [-0.0736272; 0.0; 1.44766; 0.1];

%% Do FK for all joints for all time
fk_sto = zeros( n_times, NB, 3);

%% Test FK

[~, p] = spatialForwardKinematics(model, q0.', 1, 0);
p
% fk_positions = cell(1, model.NB);
% for ii = 1 : model.NB
%     positions{ ii } = zeros(3, )
% end
% 

%% Helper functions















































