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
fp_csv_input = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/aug_kinova_constrained_worlds_gs_csv/result_aug_kinova_constrained_worlds_gs_fwd_success.csv";
fp_csv_output = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/aug_kinova_constrained_worlds_gs_csv/result_aug_kinova_constrained_worlds_gs_fwd_success_collision_check.csv";

% fp_csv_input = "/home/cesarramos/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/kinova_constrained_obstacles_from_scenarios/data_table_croco_obs.csv";
% fp_csv_output = "/home/cesarramos/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/kinova_constrained_obstacles_from_scenarios/data_table_croco_obs_collision_check.csv";

fp_urdf = "/home/cesarramos/repos/AGHF/AGHF_comparisons/urdfs/kinova.urdf";

%%
data_table = readtable(fp_csv_input);
model = create_model_from_urdf(fp_urdf);

%% Initialize two new columns
data_table.n_collisions = cell(height(data_table), 1);
data_table.obs_check = cell( height( data_table ), 1 );

% loop through the table and process each row
for ii = 1 : height( data_table )
    fprintf("%d / %d \n", ii, height(data_table));
    fp_mat_fwd = data_table.fp_fwd_mat{ ii };
    
    if fp_mat_fwd ~= "9999"
        fwd_data = load(fp_mat_fwd);
        obs_mat_values = fwd_data.obs_mat;
        q_traj_fin = fwd_data.q_traj_fwd.';
        end_fk_sto = get_fk_matrix(q_traj_fin, model);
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
