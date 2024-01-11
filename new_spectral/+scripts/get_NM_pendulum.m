close all;
clear all;
clc;

NB = 2;
Nact = 2;
% NB = 1;
% Nact = 1;
% 
% NB = 3;
% Nact = 3;

m_v = 1;
l_v = 1;

mass_func = @dynamics.sym_dynamics.sym_generated.D_2link_Ac_cm;
cor_func = @dynamics.sym_dynamics.sym_generated.C_2link_Ac_cm;
gravity_func = @dynamics.sym_dynamics.sym_generated.G_2link_Ac_cm;

% mass_func = @dynamics.sym_dynamics.sym_generated.D_3link_Ac_sg;
% cor_func = @dynamics.sym_dynamics.sym_generated.C_3link_Ac_sg;
% gravity_func = @dynamics.sym_dynamics.sym_generated.G_3link_Ac_sg;

% mass_func = @dynamics.sym_dynamics.sym_generated.D_2link_Ac_sg;
% cor_func = @dynamics.sym_dynamics.sym_generated.C_2link_Ac_sg;
% gravity_func = @dynamics.sym_dynamics.sym_generated.G_2link_Ac_sg;
% mass_func = @dynamics.sym_dynamics.sym_generated.D_1link_Ac_sg;
% cor_func = @dynamics.sym_dynamics.sym_generated.C_1link_Ac_sg;
% gravity_func = @dynamics.sym_dynamics.sym_generated.G_1link_Ac_sg;

% fp_store = "NM_1p.m";
% fp_L = "L_1p.m";

% fp_store = "NM_2p.m";
% fp_L = "L_2p.m";
% 
% fp_store = "NM_3p.m";
% fp_L = "L_3p.m";

fp_store = "NM_2p_cm.m";
fp_L = "L_2p_cm.m";
fp_M = "M_2p_cm.m";
fp_N = "N_2p_cm.m";
fp_Np1 = "Np1_2p_cm.m";
fp_Np2 = "Np2_2p_cm.m";

res = aghf.generate_NM(NB, Nact, m_v, l_v, mass_func, cor_func, gravity_func, fp_store, fp_L, fp_N, fp_M, fp_Np1, fp_Np2);