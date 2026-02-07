% Verify that kinova scenario 65, digit scenario_1 is collision free for
% all joint frames

%% 
clear all;
clc;
close all;

%%


data_digit = load("/home/cesarramos/repos/AGHF/AGHF_comparisons/digit_saved_pre_scenarios_and_scenarios/scenario_1.mat");

fp_kinova= "../../../AGHF_comparisons/urdfs/kinova.urdf";
fp_digit = '../../../AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned.urdf';


kinova_robot = importrobot(fp_kinova);
kinova_model = create_model_from_urdf(fp_kinova);
% q_ini_kinova = data_kinova.q_traj(1, :);
% q_end_kinova = data_kinova.q_traj(end, :);

digit_robot = importrobot(fp_digit);

config_standing = homeConfiguration(digit_robot);
N_digit = size( config_standing, 2 );
frames_digit = cell(1, N_digit);

for ii = 1: N_digit
    frames_digit{ii} = config_standing(ii).JointName;
end

%% For kinova
N_cases_kinova = 100;

check_kinova = zeros(N_cases_kinova, 1);

for kk = 1 : N_cases_kinova
    data_kinova = load("/home/cesarramos/repos/AGHF/AGHF_comparisons/kinova_saved_random_worlds/scenario_" + num2str(kk) + ".mat");

    for ii = 1 : size(data_kinova.q_traj, 1)
        q_kinova = data_kinova.q_traj(ii, :);
        kinova_fk = squeeze( get_fk_matrix(q_kinova, kinova_model) );
    
        for jj = 1 : size(data_kinova.obs_mat_values, 2)
            obs_center = data_kinova.obs_mat_values(1:3, jj).';
            obs_radius = data_kinova.obs_mat_values(4, jj);
            [~, ~, ~, curr_check] = get_new_fk_single(obs_center, obs_radius, kinova_fk, 1.0);
            check_kinova(kk) = check_kinova(kk) + sum(curr_check, "all");
        end
    
    end
end

%%
kk = 65;
data_kinova = load("/home/cesarramos/repos/AGHF/AGHF_comparisons/kinova_saved_random_worlds/scenario_" + num2str(kk) + ".mat");
fk_sto = get_fk_matrix(data_kinova.q_traj, kinova_model);
fk_sto = fk_sto(1: 25 : size(fk_sto, 1), :, :);
plot_scenario_and_obstacles(fk_sto, data_kinova.obs_mat_values, "kinova", false)

%% For digit
% check_digit = 0;
% 
% for ii = 1 : size(data_digit.q_traj, 1)
%     q_digit = data_digit.q_traj(ii, :);
%     digit_fk = squeeze( get_fk_matrix_with_joint_names( q_digit, digit_robot, frames_digit) );
% 
%     for jj = 1: size(data_digit.obs_mat_values, 2)
%         obs_center = data_digit.obs_mat_values(1:3, jj).';
%         obs_radius = data_digit.obs_mat_values(4, jj);     
%         [~, ~, ~, curr_check] = get_new_fk_single(obs_center, obs_radius, digit_fk, 1.0);
%         check_digit = check_digit + sum(check_digit, "all");
%     end
%     % [~, ~, ~, obs_check] = get_new_fk(obs_mat_values, end_fk_sto, 1);
% end
% 
% 
% 
% 
% 
% 


























































