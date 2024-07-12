% Given a .csv that has a column named 'fp_fwd_mat', we load that .mat
% file that corresponds to the forward simulation of an open loop
% controller and we count the number of collisions. We add this 
% count as a new column n_collision. We also create a new column called 
% collision_check that is 1 if there are no collisions, 0 otherwise.

%%
clear all;
clc;
close all;

%%


fp_csv_input = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/digit_scenario_1_tune_u_sq_csv/result_digit_scenario_1_tune_u_sq_fwd_success.csv";
fp_csv_output = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/digit_scenario_1_tune_u_sq_csv/result_digit_scenario_1_tune_u_sq_fwd_success_collision_check.csv";

fp_urdf = '../../../AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned-v2.urdf';
fp_fwd_mat = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/digit_scenario_1_tune_u_sq/grid-search-over-obstacle-digit-tune-p=8-s_max=0.1-k=10000000000.0-abs_tol=0.0001-rel_tol=0.0001-method_name=cvode-N=22-t_solve=12.248-fn_urdf=digit-v3-modified-pinned-v2.urdf-c_cons=1-k_cons=1000000.0-scenario_idx=1.-k_controller=10.mat";

%%

opts = detectImportOptions(fp_csv_input);
opts = setvartype(opts, 'fp_fwd_mat', 'string');

data_table = readtable(fp_csv_input, opts);


robot = importrobot(fp_urdf);

config_standing = homeConfiguration(robot);
N = size( config_standing, 2 );
frame_names = cell(1, N);

for ii = 1: N
    frame_names{ii} = config_standing(ii).JointName;
end

%% add obstacle, for digit only
data_fwd = load(fp_fwd_mat);
obs_mat_values = data_fwd.obs_mat;

%% Initialize two new columns
data_table.n_collisions = cell(height(data_table), 1);
data_table.obs_check = cell( height( data_table ), 1 );

% loop through the table and process each row
for ii = 1 : height( data_table )
    fprintf("%d / %d \n", ii, height(data_table));
    fp_mat_fwd = data_table.fp_fwd_mat{ ii };

    % fp_mat_fwd = data_table.fp_fwd_mat( ii );

    % replace "cesarch" by "cesarramos"
    
    if fp_mat_fwd ~= "9999"
    % if fp_mat_fwd ~= 9999
        fprintf("fp_mat_fwd: %s \n", fp_mat_fwd);
        fp_mat_fwd = strrep(fp_mat_fwd, 'cesarch', 'cesarramos');
        
        fwd_data = load(fp_mat_fwd);
        q_traj_fin = fwd_data.q_traj_fwd.';


        [end_fk_sto] = get_fk_matrix_with_joint_names( q_traj_fin, robot, frame_names);

        [~, ~, ~, obs_check] = get_new_fk(obs_mat_values, end_fk_sto, 1);
        n_collisions = sum(obs_check, "all");
        obs_check = ( n_collisions == 0 );
    
        data_table.n_collisions{ ii } = n_collisions;
        data_table.obs_check{ ii } = obs_check;
    else
        data_table.n_collisions{ ii } = "timeout";
        data_table.obs_check{ ii } = "timeout";
    end
end

%%

writetable(data_table, fp_csv_output);
