close all;
clear all;
clc;

% NB = 2;
% Nact = 2;
% NB = 1;
% Nact = 1;

NB = 3;
Nact = 3;

m_v = 1;
l_v = 1;

mass_func = @dynamics.sym_dynamics.sym_generated.D_3link_Ac_sg;
cor_func = @dynamics.sym_dynamics.sym_generated.C_3link_Ac_sg;
gravity_func = @dynamics.sym_dynamics.sym_generated.G_3link_Ac_sg;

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

fp_store = "NM_3p.m";
fp_L = "L_3p.m";

res = aghf.generate_NM(NB, Nact, m_v, l_v, mass_func, cor_func, gravity_func, fp_store, fp_L);