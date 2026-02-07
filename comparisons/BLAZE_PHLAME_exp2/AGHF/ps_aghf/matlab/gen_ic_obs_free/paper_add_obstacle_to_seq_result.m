% Add obstacles column to the results of aghf and aligator.
% This is to be run after we sequentially solve multiple scenarios.
%% 
clear all;
clc;
close all;

%%

col_aghf = "fp_fwd_mat";
col_alig = "fp_mat";
fp_kinova = "/home/cesarch/repos/AGHF/AGHF_comparisons/urdfs/kinova.urdf";

col_obstacles_aghf = "obs_mat";
col_obstacles_alig = "obstacles";

%% AGHF
fps_aghf_kinova = [
    "/home/cesarch/repos/AGHF/ps_aghf/timing_scripts/storage_single_param/paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_easy_1_n_repeat=0_csv/result_paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_easy_1_n_repeat=0_fwd_success.csv",
    "/home/cesarch/repos/AGHF/ps_aghf/timing_scripts/storage_single_param/paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_easy_2_n_repeat=0_csv/result_paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_easy_2_n_repeat=0_fwd_success.csv",
    "/home/cesarch/repos/AGHF/ps_aghf/timing_scripts/storage_single_param/paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_easy_3_n_repeat=0_csv/result_paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_easy_3_n_repeat=0_fwd_success.csv",
    "/home/cesarch/repos/AGHF/ps_aghf/timing_scripts/storage_single_param/paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_easy_4_n_repeat=0_csv/result_paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_easy_4_n_repeat=0_fwd_success.csv",
    "/home/cesarch/repos/AGHF/ps_aghf/timing_scripts/storage_single_param/paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_easy_5_n_repeat=0_csv/result_paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_easy_5_n_repeat=0_fwd_success.csv",
    "/home/cesarch/repos/AGHF/ps_aghf/timing_scripts/storage_single_param/paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_easy_6_n_repeat=0_csv/result_paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_easy_6_n_repeat=0_fwd_success.csv",
    "/home/cesarch/repos/AGHF/ps_aghf/timing_scripts/storage_single_param/paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_easy_7_n_repeat=0_csv/result_paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_easy_7_n_repeat=0_fwd_success.csv",
    "/home/cesarch/repos/AGHF/ps_aghf/timing_scripts/storage_single_param/paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_easy_8_n_repeat=0_csv/result_paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_easy_8_n_repeat=0_fwd_success.csv",
    "/home/cesarch/repos/AGHF/ps_aghf/timing_scripts/storage_single_param/paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_easy_9_n_repeat=0_csv/result_paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_easy_9_n_repeat=0_fwd_success.csv",
    "/home/cesarch/repos/AGHF/ps_aghf/timing_scripts/storage_single_param/paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_easy_10_n_repeat=0_csv/result_paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_easy_10_n_repeat=0_fwd_success.csv",
    % "paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_hard_1_n_repeat=0_csv",
    % "paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_hard_2_n_repeat=0_csv",
    % "paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_hard_3_n_repeat=0_csv",
    % "paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_hard_4_n_repeat=0_csv",
    % "paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_hard_5_n_repeat=0_csv",
    % "paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_hard_6_n_repeat=0_csv",
    % "paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_hard_8_n_repeat=0_csv",
    % "paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_hard_9_n_repeat=0_csv",
    % "paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_hard_10_n_repeat=0_csv",
]; % path to the fwd success
for ii = 1 : length(fps_aghf_kinova)
    parallel_add_obstacles(fps_aghf_kinova(ii), fps_aghf_kinova(ii), ...
        fp_kinova, "kinova", col_aghf, col_obstacles_aghf);
end
disp("kinova aghf");


%% Aligator
% fps_alig_kinova = [
%     "/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/timing_scripts/storage_single_param/paper_alig_single_param_seq_N=7_scenario_n=test_easy_1_n_repeat=0/data_table_alig.csv",
%     "/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/timing_scripts/storage_single_param/paper_alig_single_param_seq_N=7_scenario_n=test_easy_2_n_repeat=0/data_table_alig.csv",
%     "/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/timing_scripts/storage_single_param/paper_alig_single_param_seq_N=7_scenario_n=test_easy_3_n_repeat=0/data_table_alig.csv",
%     "/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/timing_scripts/storage_single_param/paper_alig_single_param_seq_N=7_scenario_n=test_easy_4_n_repeat=0/data_table_alig.csv",
%     "/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/timing_scripts/storage_single_param/paper_alig_single_param_seq_N=7_scenario_n=test_easy_5_n_repeat=0/data_table_alig.csv",
%     "/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/timing_scripts/storage_single_param/paper_alig_single_param_seq_N=7_scenario_n=test_easy_6_n_repeat=0/data_table_alig.csv",
%     "/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/timing_scripts/storage_single_param/paper_alig_single_param_seq_N=7_scenario_n=test_easy_7_n_repeat=0/data_table_alig.csv",
%     "/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/timing_scripts/storage_single_param/paper_alig_single_param_seq_N=7_scenario_n=test_easy_8_n_repeat=0/data_table_alig.csv",
%     "/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/timing_scripts/storage_single_param/paper_alig_single_param_seq_N=7_scenario_n=test_easy_9_n_repeat=0/data_table_alig.csv",
%     "/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/timing_scripts/storage_single_param/paper_alig_single_param_seq_N=7_scenario_n=test_easy_10_n_repeat=0/data_table_alig.csv",
% ];
% for ii = 1 : length(fps_alig_kinova)
%     parallel_add_obstacles(fps_alig_kinova(ii), fps_alig_kinova(ii), ...
%     fp_kinova, "kinova", col_alig, col_obstacles_alig);
% end
% disp("kinova aligator");