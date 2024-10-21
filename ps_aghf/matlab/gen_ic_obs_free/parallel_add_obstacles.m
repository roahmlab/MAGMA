function parallel_add_obstacles(fp_csv_input, fp_csv_output, fp_urdf, robot_name, name_fwd_mat, field_obstacles)

% Adds columns 'n_collisions', 'obs_check' to a table stored as a csv.
% Only for digit we use matlab's FK code

% opts = detectImportOptions(fp_csv_input);
% opts = setvartype(opts, name_fwd_mat, 'string');
% opts = setvartype(opts, 't_solve', 'double');

% data_table = readtable(fp_csv_input, opts);

% Read the table with comma delimiter
data_table = readtable(fp_csv_input, 'Delimiter', ',');

% Force the specific columns to desired types
data_table.(name_fwd_mat) = string(data_table.(name_fwd_mat));  % Convert the specified column to string
data_table.t_solve = double(data_table.t_solve);                % Convert 't_solve' to double


data_table.n_collisions = cell(height(data_table), 1);
data_table.obs_check = cell( height( data_table ), 1 );

col_fwd_mat = data_table.(name_fwd_mat);
n_collisions_col = data_table.n_collisions;
obs_check_col = data_table.obs_check;

if robot_name == "kinova"
    model = create_model_from_urdf(fp_urdf);
    frame_names = [];
elseif robot_name == "digit"
    model = importrobot(fp_urdf);
    frame_names = get_frame_names(model);
end

parfor ii = 1 : height( data_table )
    fp_mat_fwd = col_fwd_mat(ii);
    fprintf("ii: %d, %s \n", ii, fp_mat_fwd);

    if (str2double(fp_mat_fwd) ~= 9999) && (str2double(fp_mat_fwd) ~= 88888)
        fwd_data = load(fp_mat_fwd);

        if isfield(fwd_data, "q_traj_fwd")
            
            obs_mat_values = fwd_data.(field_obstacles);

            try
                q_traj_fin = fwd_data.q_traj_fwd.';
            catch ME
                fprintf('An error occurred: %s\n', ME.message);
                fprintf("fp_mat_fwd: %s \n", fp_mat_fwd);
                % throw(ME);
            end
            
            if robot_name == "kinova"
                end_fk_sto = get_fk_matrix(q_traj_fin, model);
            elseif robot_name == "digit"
                end_fk_sto = get_fk_matrix_with_joint_names( q_traj_fin, model, frame_names);
            end

            [~, ~, ~, obs_check] = get_new_fk(obs_mat_values, end_fk_sto, 1);
            n_collisions = sum(obs_check, "all");
            obs_check = ( n_collisions == 0 );
        
            n_collisions_col{ii} = n_collisions;
            obs_check_col{ii} = obs_check;            

        else
            n_collisions_col{ii} = "solver_failed";
            obs_check_col{ii} = "solver_failed";
        end            

    else
        n_collisions_col{ii} = "timeout";
        obs_check_col{ii} = "timeout";
    end            

end

data_table.n_collisions = n_collisions_col;
data_table.obs_check = obs_check_col;

writetable(data_table, fp_csv_output);

end

function [frame_names] = get_frame_names(robot)

config_standing = homeConfiguration(robot);
N = size( config_standing, 2 );
frame_names = cell(1, N);

for ii = 1: N
    frame_names{ii} = config_standing(ii).JointName;
end

end
