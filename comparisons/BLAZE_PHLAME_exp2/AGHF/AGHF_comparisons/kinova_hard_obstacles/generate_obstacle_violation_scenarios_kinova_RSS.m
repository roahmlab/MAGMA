close all; clear; clc;

%% Imports

addpath(genpath('../../AGHF_pinnochio/'))
addpath(genpath('../../ps_aghf/matlab/Waiter_experiments/waiter_utils'))
addpath(genpath('../../ps_aghf/matlab/new_cheb_utils'))
addpath(genpath("../../ps_aghf/matlab/gen_ic_obs_free"));
addpath(genpath("../../ps_aghf/video_creation"));
addpath(genpath("../../AGHF_pinnochio"));

%% Setup

% flag to see final generated scenario or not
visualize_scenario = 0;

%colors for visualizing initial and final position
color_ini = [0, 0.5, 0.5];
color_end = [1, 0.84, 0];

% Path to Kinova Gen3 URDF file
fp_urdf = "../../AGHF_comparisons/urdfs/kinova-gen3/kinova.urdf";

% Create the robot model from URDF
model = create_model_from_urdf(fp_urdf);

% import robot for visualization
robot = importrobot(fp_urdf);
robot.DataFormat = 'col';

% Directory containing .mat files
sourceDir = pwd;
mat_files = dir(fullfile(sourceDir, '*.mat'));
targetDir = fullfile(sourceDir, '../RSS_PHLAME2_scenarios/kinova_constrained_obs/');

% Ensure target directory exists
if ~exist(targetDir, 'dir')
    mkdir(targetDir);
end

%% Specify constraints

q_min = (2 * pi / 360) * [-1e19, -128.9, -1e19, -147.8, -1e19, -120.3, -1e19];
q_max = (2 * pi / 360) * [1e19, 128.9, 1e19, 147.8, 1e19, 120.3, 1e19];

qd_min = (2 * pi / 360) * [-100, -100, -100, -100, -180, -180, -180];
qd_max = (2 * pi / 360) * [100, 100, 100, 100, 180, 180, 180];

u_min = [-56.7, -56.7, -56.7, -56.7, -29.4, -29.4, -29.4];
u_max = [56.7, 56.7, 56.7, 56.7, 29.4, 29.4, 29.4];

x_max = [q_max, qd_max];
x_min = [q_min, qd_min];

%% Loop through all .mat files in the directory
p_vec = 5:2:10;

for kk = 1:length(p_vec)
    p = p_vec(kk);
    foldername = strcat('kinova_obs_p_',num2str(p));
    targetDir_p = fullfile(targetDir, foldername);

    % Ensure p specific directory exists
    if ~exist(targetDir_p, 'dir')
        mkdir(targetDir_p);
    end

    for k = 1:length(mat_files)
        % Load current .mat file
        current_file = fullfile(sourceDir, mat_files(k).name);
        data = load(current_file);
        
        % Extract obstacle data and trajectory
        obs_mat_values = data.obs_mat_values;  % 4 x num_obstacles
        q_traj = data.q_traj;             % trajectory positions
        qd_start = data.qd_start;
        qd_end = data.qd_end;

        % Only extract max 10 obstacles
        if size(obs_mat_values,2) > 10
            obs_mat_values = obs_mat_values(:,1:10);
        end

        % Estimate time derivative qd_traj if not provided
        % Assuming uniform time sampling from 0 to 2 seconds over the length of q_traj
        n_samples = size(q_traj, 1);
        N = size(q_traj, 2);
        t_samples = linspace(0, 2, n_samples)';
        dt = t_samples(2) - t_samples(1);
    
        % Create a straight-line interpolation of joint velocities from qd_start to qd_end
        qd_traj = zeros(n_samples, N);
        for j = 1:N
            qd_traj(:, j) = linspace(data.qd_start(j), data.qd_end(j), n_samples)';
        end
        
        % Compute Chebyshev interpolation at degree p
        init_Xi = generate_ps_traj_from_q_traj(q_traj, qd_traj, p);
        
        % Extract interpolated joint positions at Chebyshev nodes (exclude velocities)
        q_cheb = init_Xi(:, 1:N);  % each row corresponds to a Chebyshev node
        
        % Compute forward kinematics for each Chebyshev node
        % q_cheb (num_nodes x N),
        % joint_positions (num_nodes) x (num_joints) x 3 (for x,y,z coordinates)
        joint_positions = get_fk_matrix(q_cheb, model);
       
        
        % Introduce collision:
        % For demonstration, take the first obstacle and move its center to the 
        % position of the last joint at one of the middle Chebyshev nodes.
        if ~isempty(obs_mat_values)

            node_index = ceil(p/2);    % one of the middle Chebyshev nodes
            joint_index = 7;   % last joint
            
            joint_pos = squeeze(joint_positions(node_index, joint_index, :))';
            
            % Update the first obstacle's center to this joint position
            obs_mat_values(1:3, 1) = joint_pos;
            obs_mat_values(4, 1) = obs_mat_values(4, 1);  % keep existing radius or set a new one
            
            fprintf('Updated obstacle 1 in file %s to cause collision.\n', mat_files(k).name);
        end
        
        % Check for collisions using collision detection code:
        n_obstacles = size(obs_mat_values, 2);
        n_collisions = 0;
        for ii = 1:n_obstacles
            obs_center = obs_mat_values(1:3, ii).';
            obs_radius = obs_mat_values(4, ii);
            obs_center = reshape(obs_center, [1, 1, 3]);
            
            % Compute distance from obstacle center to all joint positions at all nodes
            diff = joint_positions - obs_center;
            l2_norm = vecnorm(diff, 2, 3);
            
            % Check if any joint is within the obstacle's radius
            if any(l2_norm(:) < obs_radius)
                fprintf('Collision detected at obstacle %d in file %s.\n', ii, mat_files(k).name);
                n_collisions = n_collisions + 1;
            end
        end
        fprintf('Total collisions in file %s: %d\n', mat_files(k).name, n_collisions);

        if visualize_scenario
            %% Visualize initial and final position
            init_Xi_flip = flip(init_Xi,1);
            % visualize initial position
            figure;
            ini_handle = show(robot, init_Xi_flip(1,1:7).', "Visuals", "on", "Frames", "off");
            for i = 1:length(ini_handle.Children)
                try
                    ini_handle.Children(i).FaceColor = color_ini;
                catch
                    here = 1;
                end
            end     
            hold on;
            length(ini_handle.Children)
            % visualize final position
            end_handle = show(robot, init_Xi_flip(end,1:7).', "Visuals", "on", "Frames", "off");
            length(ini_handle.Children)
            for i = 1:length(end_handle.Children)
                try
                    if norm( end_handle.Children(i).FaceColor - color_ini ) > 0
                        end_handle.Children(i).FaceColor = color_end;
                        end_handle.Children(i).FaceAlpha = alpha_ini_end;
                    end
                catch
                    here = 1;
                end
            end     
            hold on;

            % visualize intermediate nodes
            for i = 2:size(init_Xi,1)-1
                curr_config = init_Xi_flip(i,1:7).';
                show(robot, curr_config, "Visuals", "on", "Frames", "off");
                hold on;
            end
                
            % visualize obstacles
            hold on;
            obstacles = obs_mat_values.';
            for i = 1:size(obstacles, 1)
                draw_sphere(obstacles(i, 1:3), obstacles(i, 4));
            end
             
        end
        
        %% Extract index from the filename (assuming 'test_easy_' or 'test_hard_')
        tokens = regexp(mat_files(k).name, 'test_(easy|hard)_(\d+)', 'tokens');
        difficulty = tokens{1}{1};  % 'easy' or 'hard'
        idx = tokens{1}{2};         % Extract the numerical index
        if strcmp(difficulty, 'easy')
            new_filename = sprintf('scenario_e_%s_p%d.mat', idx, p);
        else
            new_filename = sprintf('scenario_h_%s_p%d.mat', idx, p);
        end
        %% Save mat file
        outputfile = fullfile(targetDir_p, new_filename);
        save(outputfile,"obs_mat_values","q_traj","qd_end","qd_start","u_max","u_min","x_max","x_min")
    end
end
