clear all;
clc;
close all;

%Specify barrier constraints
obs_barr = 1;
state_barr = 0;
control_barr = 0;

% Will do it only for the double pendulum without constraints
NB = 2;
Nact = 2;
% import dynamics.sym_dynamics.sym_generated.D_2link_Ac_cm
% import dynamics.sym_dynamics.sym_generated.C_2link_Ac_cm
% import dynamics.sym_dynamics.sym_generated.G_2link_Ac_cm
mass_func = @D_2link_Ac_cm;
cor_func = @C_2link_Ac_cm;
gravity_func = @G_2link_Ac_cm;

m_v = 1;
l_v = 1;
g_v = 9.81;

if obs_barr && state_barr && control_barr 
    % fn_NM = "NM_2p_cm_obs_barr.m";
    fn_NM = "NM_2p_cm_obs_state_control_barr.m";
    fn_barr = "barr_2p_obs_state_control_barr.m"; 
    fn_barr_obstacles = "barr_obstacles_2p_barr.m";
    fn_barr_control = "barr_control_2p_barr.m";
    fn_barr_states = "barr_states_2p_barr.m";
    
elseif obs_barr && state_barr
    fn_NM = "NM_2p_cm_obs_state_barr.m";
    fn_barr = "barr_2p_obs_state_barr.m"; 
    fn_barr_obstacles = "barr_obstacles_2p_barr.m";
    fn_barr_control = [];
    fn_barr_states = "barr_states_2p_barr.m";

elseif obs_barr
    fn_NM = "NM_2p_cm_obs_barr.m";
    fn_barr = "barr_2p_obs_barr.m"; 
    fn_barr_obstacles = "barr_obstacles_2p_barr.m";
    fn_barr_control = [];
    fn_barr_states = [];

elseif state_barr
    fn_NM = "NM_2p_cm_state_barr.m";
    fn_barr = "barr_2p_obs_barr.m"; 
    fn_barr_obstacles = [];
    fn_barr_control = [];
    fn_barr_states =  "barr_states_2p_barr.m";

end


% fn_NM = "NM_2p_cm_state_barr.m";
% fn_barr = "barr_2p_state_barr.m";
% fn_barr_obstacles = [];
% fn_barr_control = [];
% fn_barr_states = "barr_states_2p_barr.m";

fn_L = "L_2p_cm_barr.m";
fn_u_real = "get_u_real_2p_barr.m";
fn_solve_jerk = "solve_N_jerk_2p_barr.m";
fp_M = "M_2p_cm_barr.m";
fp_N = "N_2p_cm_barr.m";
% fn_jerk_A = "get_A_jerk_2p_barr.m";
% fn_jerk_f = "get_f_jerk_2p_barr.m";
fn_jerk_A = [];
fn_jerk_f = [];

obs_info_size = 3;

generate_NM_with_barrierfunc(NB, Nact, m_v, l_v, g_v, ...
    mass_func, cor_func, gravity_func, fn_NM, fn_u_real, ...
    fn_barr_control, fn_barr_states, fn_barr, fn_solve_jerk, ...
    fn_jerk_A, fn_jerk_f,fn_L,fp_N,fp_M,fn_barr_obstacles,obs_info_size)