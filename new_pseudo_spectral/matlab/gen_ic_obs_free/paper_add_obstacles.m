% Add obstacles for aghf, croco, aligator kinova scenario 65

%%
clear all;
clc;
close all;

%%

% fp_65_aghf = "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/storage/paper_parallel_kinova_scenario_65_obs_csv/result_paper_parallel_kinova_scenario_65_obs_fwd_success_CORR.csv";
% fps_aghf_kinova = [...
%     "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/storage/paper_parallel_kinova_scenario_12_obs_csv/result_paper_parallel_kinova_scenario_12_obs_fwd_success.csv",
%     "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/storage/paper_parallel_kinova_scenario_13_obs_csv/result_paper_parallel_kinova_scenario_13_obs_fwd_success.csv",
%     "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/storage/paper_parallel_kinova_scenario_22_obs_csv/result_paper_parallel_kinova_scenario_22_obs_fwd_success.csv",
%     "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/storage/paper_parallel_kinova_scenario_48_obs_csv/result_paper_parallel_kinova_scenario_48_obs_fwd_success.csv",
%     "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/storage/paper_parallel_kinova_scenario_65_obs_csv/result_paper_parallel_kinova_scenario_65_obs_fwd_success.csv"
% ]

% fps_croco_kinova = [...
%     "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_scenario_obs_kinova_line_and_rnea/data_table_croco.csv",
%     "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_scenario_obs_kinova_x0_rnea/data_table_croco.csv",
%     "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_scenario_obs_kinova_zeros/data_table_croco.csv"
% ];

% fps_alig_kinova = [...
%     "/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage/paper_kinova_scenario_obs_solve_line_and_rnea/data_table_alig.csv",
%     "/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage/paper_kinova_scenario_obs_solve_x0_rnea_rollout/data_table_alig.csv",
%     "/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage/paper_kinova_scenario_obs_solve_zeros/data_table_alig.csv",
%     "/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage/paper_kinova_scenario_obs_solve_zeros_u_rollout_x/data_table_alig.csv"
% ];

% col_aghf = "fp_fwd_mat";
col_croco = "fp_mat";
% col_alig = "fp_mat";
% fp_kinova = "/home/cesarch/repos/AGHF/AGHF_comparisons/urdfs/kinova.urdf";
fp_digit = '/home/cesarch/repos/AGHF/AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned.urdf';

% col_obstacles_aghf = "obs_mat";
col_obstacles_croco = "obstacles";
% col_obstacles_alig = "obstacles";

% %% AGHF
% for ii = 1 : length(fps_aghf_kinova)
%     parallel_add_obstacles(fps_aghf_kinova(ii), fps_aghf_kinova(ii), fp_kinova, "kinova", col_aghf, col_obstacles_aghf);
% end
% disp("kinova aghf");

% %% Croco
% for ii = 1 : length(fps_croco_kinova)
%     parallel_add_obstacles(fps_croco_kinova(ii), fps_croco_kinova(ii), fp_kinova, "kinova", col_croco, col_obstacles_croco);
% end
% disp("kinova croco");

% %% Aligator
% for ii = 1 : length(fps_alig_kinova)
%     parallel_add_obstacles(fps_alig_kinova(ii), fps_alig_kinova(ii), fp_kinova, "kinova", col_alig, col_obstacles_alig);
% end
% disp("kinova aligator");

%% Add obstacles for aghf, croco, aligator digit scenario 1

% fp_digit_1_aghf = "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/storage/paper_parallel_digit_obs_scenario_1_csv/result_paper_parallel_digit_obs_scenario_1_fwd_success_CORR.csv";
% fps_aghf_digit = [...
%     "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/storage/paper_parallel_digit_obs_scenario_2_csv/result_paper_parallel_digit_obs_scenario_2_fwd_success.csv",
%     "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/storage/paper_parallel_digit_obs_scenario_4_csv/result_paper_parallel_digit_obs_scenario_4_fwd_success.csv",
%     "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/storage/paper_parallel_digit_obs_scenario_6_csv/result_paper_parallel_digit_obs_scenario_6_fwd_success.csv",
%     "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/storage/paper_parallel_digit_obs_scenario_8_csv/result_paper_parallel_digit_obs_scenario_8_fwd_success.csv",
%     "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/storage/paper_parallel_digit_obs_scenario_10_csv/result_paper_parallel_digit_obs_scenario_10_fwd_success.csv"
% ]

fps_croco_digit = [...
    "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_digit_step_scenario_2_11_obstacles_line_and_rnea/data_table_croco.csv",
    "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_digit_step_scenario_2_11_obstacles_x0_rnea/data_table_croco.csv",
    "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_digit_step_scenario_2_11_obstacles_zeros/data_table_croco.csv"
]

% fps_alig_digit = [...
%     "/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage/paper_digit_scenarios_2_11_obs_solve_only_line_and_rnea/data_table_alig.csv",
%     "/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage/paper_digit_scenarios_2_11_obs_solve_only_x0_rnea_rollout/data_table_alig.csv",
%     "/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage/paper_digit_scenarios_2_11_obs_solve_only_zeros/data_table_alig.csv",
%     "/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage/paper_digit_scenarios_2_11_obs_solve_only_zeros_u_rollout_x/data_table_alig.csv"
% ]

%% AGHF
% for ii = 1 : length(fps_aghf_digit)
%     parallel_add_obstacles(fps_aghf_digit(ii), fps_aghf_digit(ii), fp_digit, "digit", col_aghf, col_obstacles_aghf);
% end
% disp("digit steps aghf");

%% Croco

for ii = 1 : length(fps_croco_digit)
    parallel_add_obstacles(fps_croco_digit(ii), fps_croco_digit(ii), fp_digit, "digit", col_croco, col_obstacles_croco);
end
disp("digit stepscroco");

%% Aligator

% for ii = 1 : length(fps_alig_digit)
%     parallel_add_obstacles(fps_alig_digit(ii), fps_alig_digit(ii), fp_digit, "digit", col_alig, col_obstacles_alig);
% end
% disp("digit steps aligator");
