close all; clear; clc;

% close all; 
clear; 
clc;

%% Imports
addpath(genpath('../../AGHF_pinnochio/'))

%% Load all files in the directory and set destination folder to save output files
matFiles = dir('*.mat');

sourceDir = pwd;

targetDir = fullfile(sourceDir, '../RSS_PHLAME2_scenarios/kinova_constrained_no_obs_xmax/');

% Ensure target directory exists
if ~exist(targetDir, 'dir')
    mkdir(targetDir);
end


%% initialization

fp_urdf = "../urdfs/kinova.urdf";
easy = 0; %flag to select whether to visualize the eay or hard scenarios

robot = importrobot(fp_urdf);
robot.DataFormat = 'col';
model = create_model_from_urdf(fp_urdf);
robot = importrobot(fp_urdf);

color_ini = [0, 0.5, 0.5];
color_end = [1, 0.84, 0];

%%
base_name_no_obs = 'kinova_no_obs_scene_';
q_min = (2 * pi / 360) * [-1e19, -128.9, -1e19, -147.8, -1e19, -120.3, -1e19];
q_max = (2 * pi / 360) * [1e19, 128.9, 1e19, 147.8, 1e19, 120.3, 1e19];

qd_min = (2 * pi / 360) * [-100, -100, -100, -100, -180, -180, -180];
qd_max = (2 * pi / 360) * [100, 100, 100, 100, 180, 180, 180];

u_min = [-56.7, -56.7, -56.7, -56.7, -29.4, -29.4, -29.4];
u_max = [56.7, 56.7, 56.7, 56.7, 29.4, 29.4, 29.4];

x_max = [q_max, qd_max];
x_min = [q_min, qd_min];

for i = 1:length(matFiles)
    filename = matFiles(i).name;
    data = load(filename);
    
    obs_mat_values = data.obs_mat_values;
    q_traj = data.q_traj;
    qd_end = data.qd_end;
    qd_start = data.qd_start;

    new_filename = strcat(base_name_no_obs, num2str(i),'.mat');
    outputfile = strcat(targetDir,new_filename);
    save(outputfile,"q_traj","qd_end","qd_start","u_max","u_min","x_max","x_min")
end