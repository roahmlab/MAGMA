clear all;
clc;
close all;

%%
fp_folder = '/home/cesarramos/Downloads/kinova_raptor/Kinova_obs_experiment2';

scenario_names = ["scene_002", "scene_003", "scene_004", "scene_005", ...
                  "scene_016", "scene_017", "scene_018", "scene_019", ...
                  "scene_020", "scene_021"];

% fns  = [];
for ii = 1 : length(scenario_names)
    fprintf("%f / %f \n", ii, length(scenario_names));
    % fns = [fns, sprintf("finer_trajectory-AGHF-Kinova_%s_trial=1.txt", scenario_names(ii)) ];
    fp_file = fullfile( fp_folder, sprintf("finer_trajectory-AGHF-Kinova_%s_trial=1.txt", scenario_names(ii) ) );
    [q, qd, qdd, u] = parse_trajectory(fp_file);
    % store in a matfile
    fp_mat = fullfile(fp_folder, sprintf("finer_trajectory-AGHF-Kinova_%s_trial=1.mat", scenario_names(ii) ) );
    save(fp_mat, 'q', 'qd', 'qdd', 'u');
end
% finer_trajectory-AGHF-Kinova_{scene_name}_trial=1.txt

%% test

% fp_test = fullfile(fp_folder, fns(1));

% [q, qd, qdd, u] = parse_trajectory(fp_test);


%% Helper functions

function [q, qd, qdd, u] = parse_trajectory(filename)
    % This file parses the output files from RAPTOR. In this case p is the
    % degree of the Bezier polynomial and thus the number of nodes and N is
    % the number of bodies.

    % Open the file
    fid = fopen(filename, 'r');
    if fid == -1
        error('Cannot open file: %s', filename);
    end
    
    % Read the data
    data = textscan(fid, '%f');
    fclose(fid);
    
    % Convert the data to a matrix
    data = data{1};
    
    % Define the number of joints and the number of time steps
    N = 7; % 7 for the kinova
    p = length(data) / (N * 4); 
    
    % Reshape the data into separate matrices
    q = reshape(data(1:N*p), [p, N]).';
    qd = reshape(data(N*p+1:2*N*p), [p, N]).';
    qdd = reshape(data(2*N*p+1:3*N*p), [p, N]).';
    u = reshape(data(3*N*p+1:end), [p, N]).';


end