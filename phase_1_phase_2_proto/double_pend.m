close all;
clear all;
clc;

%% Add paths
addpath("folder_sym/");

%% Generate the symbolic RHS
NB = 2;
mass_fn = "D_" + string(NB) + "link_Ac_cm";
cor_fn = "C_" + string(NB) + "link_Ac_cm";
gravity_fn = "G_" + string(NB) + "link_Ac_cm";

