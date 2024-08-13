% Add obstacles for aghf, croco, aligator kinova scenario 65

%%
clear all;
clc;
close all;

%%

fp_65_aghf = "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/storage/paper_parallel_kinova_scenario_65_obs_csv/result_paper_parallel_kinova_scenario_65_obs_fwd_success_CORR.csv";

fps_65_croco = [...
    "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_scenario_65_obs_kinova_line_and_rnea/data_table_croco.csv",
    "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_scenario_65_obs_kinova_x0_rnea/data_table_croco.csv",
    "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_scenario_65_obs_kinova_zeros/data_table_croco.csv"
];

fps_65_aligator = [...
    "/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage/paper_kinova_sc_65_obs_line_and_rnea/data_table_alig.csv",
    "/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage/paper_kinova_sc_65_obs_x0_rnea_rollout/data_table_alig.csv",
    "/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage/paper_kinova_sc_65_obs_zeros/data_table_alig.csv",
    "/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage/paper_kinova_sc_65_obs_zeros_u_rollout_x/data_table_alig.csv"    
];

col_aghf = "fp_fwd_mat";
col_croco = "fp_mat";
col_alig = "fp_mat";
fp_kinova = "/home/cesarch/repos/AGHF/AGHF_comparisons/urdfs/kinova.urdf";
fp_digit = '/home/cesarch/repos/AGHF/AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned.urdf';

col_obstacles_aghf = "obs_mat";
col_obstacles_croco = "obstacles";
col_obstacles_alig = "obstacles";

%% AGHF

parallel_add_obstacles(fp_65_aghf, fp_65_aghf, fp_kinova, "kinova", col_aghf, col_obstacles_aghf);
disp("kinova aghf");



%% Croco

for ii = 1 : length(fps_65_croco)
    parallel_add_obstacles(fps_65_croco(ii), fps_65_croco(ii), fp_kinova, "kinova", col_croco, col_obstacles_croco);
end
disp("kinova croco");
%% Aligator

for ii = 1 : length(fps_65_aligator)
    parallel_add_obstacles(fps_65_aligator(ii), fps_65_aligator(ii), fp_kinova, "kinova", col_alig, col_obstacles_alig);
end
disp("kinova aligator");

%% Add obstacles for aghf, croco, aligator digit scenario 1

fp_digit_1_aghf = "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/storage/paper_parallel_digit_obs_scenario_1_csv/result_paper_parallel_digit_obs_scenario_1_fwd_success_CORR.csv";

fps_digit_1_croco = [...
    "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_digit_step_scenario_1_line_and_rnea/data_table_croco.csv",
    "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_digit_step_scenario_1_x0_rnea/data_table_croco.csv",
    "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_digit_step_scenario_1_zeros/data_table_croco.csv"
]

fps_digit_1_alig = [...
    "/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage/paper_digit_sc_1_obs_line_and_rnea/data_table_alig.csv",
    "/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage/paper_digit_sc_1_obs_x0_rnea_rollout/data_table_alig.csv",
    "/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage/paper_digit_sc_1_obs_zeros/data_table_alig.csv",
    "/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage/paper_digit_sc_1_obs_zeros_u_rollout_x/data_table_alig.csv"    
]

%% AGHF

parallel_add_obstacles(fp_digit_1_aghf, fp_digit_1_aghf, fp_digit, "digit", col_aghf, col_obstacles_aghf);
disp("digit scenario 1 aghf");

%% Croco

for ii = 1 : length(fps_digit_1_croco)
    parallel_add_obstacles(fps_digit_1_croco(ii), fps_digit_1_croco(ii), fp_digit, "digit", col_croco, col_obstacles_croco);
end
disp("digit scenario 1 croco");

%% Aligator

for ii = 1 : length(fps_digit_1_alig)
    parallel_add_obstacles(fps_digit_1_alig(ii), fps_digit_1_alig(ii), fp_digit, "digit", col_alig, col_obstacles_alig);
end
disp("digit scenario 1 aligator");
