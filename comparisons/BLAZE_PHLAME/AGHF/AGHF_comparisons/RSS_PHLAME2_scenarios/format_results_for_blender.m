
addpath(genpath("kinova_constrained_obs_results/"))
% Directory containing .mat files
currDir = pwd;
sourceDir = fullfile(currDir, 'kinova_constrained_obs_results');
mat_files = dir(fullfile(sourceDir, '*.mat'));
targetDir = fullfile(currDir, 'kinova_constrained_blender_trajectories');

new_filename = "test_traj_for_blender.mat";
outputfile = fullfile(targetDir, new_filename);

% Ensure target directory exists
if ~exist(targetDir, 'dir')
    mkdir(targetDir);
end

for k = 1:length(mat_files)
        % Load current .mat file
        current_file = fullfile(sourceDir, mat_files(k).name);
        load(current_file);
        
        q_traj_fwd = q_traj_fwd.';
        obs_mat = obs_mat.';
        solution_y = solution_y.';
        solution_t = (solution_t+1).';
        q_start = q_traj_fwd(1,:)';
        q_goal = q_traj_fwd(end,:)';

        save(outputfile,"q_traj_fwd","q_traj_ini_guess","solution_t","obs_mat","q_start","q_goal")
end

