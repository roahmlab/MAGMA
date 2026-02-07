clear all;
clc;
close all;

import aghf.generate_N_w_control_state_constraint

% Will do it only for the double pendulum without constraints
NB = 2;
Nact = 2;
import dynamics.sym_dynamics.sym_generated.D_2link_Ac_sg
import dynamics.sym_dynamics.sym_generated.C_2link_Ac_sg
import dynamics.sym_dynamics.sym_generated.G_2link_Ac_sg
mass_func = @D_2link_Ac_sg;
cor_func = @C_2link_Ac_sg;
gravity_func = @G_2link_Ac_sg;

m_v = 1;
l_v = 1;
g_v = 9.81;

fn_N = "N_2p.m";
fn_u_real = "get_u_real_2p.m";
fn_barr_control = [];
fn_barr_states = [];
fn_barr = [];
fn_solve_jerk = "solve_N_jerk_2p.m";
fn_jerk_A = "get_A_jerk_2p.m";
fn_jerk_f = "get_f_jerk_2p.m";

generate_N_w_control_state_constraint(NB, Nact, m_v, l_v, g_v, ...
    mass_func, cor_func, gravity_func, fn_N, fn_u_real, ...
    fn_barr_control, fn_barr_states, fn_barr, fn_solve_jerk, ...
    fn_jerk_A, fn_jerk_f)