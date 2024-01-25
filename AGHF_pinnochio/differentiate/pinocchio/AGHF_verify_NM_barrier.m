% Example script for getting the N for the AGHF

%% Load in URDF and other info
close all; clear; clc;

%add paths with symbolic fucntions for 2 link dynamics and extracted terms
%of the AGHF to verify correctness
addpath('../../../aghf_c/urdf_aghf/n_link/sym_generated')
addpath('../../../aghf_c/urdf_aghf/urdf')
addpath('../../../spectral/verify_N_pinnochio')
addpath(genpath('../../../new_spectral/'))
import aghf.sym_generated.*

urdf_filename = 'dpend_v6.urdf';
% urdf_filename = 'kinova.urdf';

% make sure this is global path
urdf_filename = which(urdf_filename);

% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_filename);

% choose Nt random configurations
Nt=1;

x = rand(2*model.NB, Nt);
xd = rand(2*model.NB, Nt);
xdd = rand(2*model.NB, Nt);
tau = rand(model.NB, Nt);

x_max = rand(2*model.NB, Nt);
obs_vals = rand(2*model.NB, Nt);
k = 10000;
%extract model info to pass to get_N
NB = model.NB;
jtype = model.jtype;
Xtree = model.Xtree;
parent = model.parent;
I = model.I;
transmissionInertia = repmat({0},1,NB);

%% Build barrier function to pass in

FK_n = [cos(x(1)) + cos(x(1)+x(2));
        sin(x(1)) + sin(x(1)+x(2))];

dFK_dx = [- sin(x(2) + x(1)) - sin(x(1)), cos(x(2) + x(1)) + cos(x(1)); 
            -sin(x(2) + x(1)), cos(x(2) + x(1))];
tau = 1e-2;


% barr = 1 + exp((R.^2 - ((FK_n-xmax_s(1:2)).'*(FK_n-xmax_s(1:2))))/tau)
% 
% dbarr_dx_ana = 2/tau*dFK_dx*((xmax_s(1:2)-FK_n))*(barr-1)
% dbarr_dt_ana = dbarr_dx_ana.'*xd_s(1:2)


barr = 1 + exp((obs_vals(3).^2 - ((obs_vals(1:2)-FK_n).'*(obs_vals(1:2)-FK_n)) )/tau);

barr_sym = barr_2p_barr_ram(x,xd,xdd,obs_vals,k);

dbarr_dx_ana = [2/tau*dFK_dx*((obs_vals(1:2)-FK_n))*(barr-1);zeros(NB,1)];
dbarr_dt_ana = dbarr_dx_ana.'*xd;

dbarr_dx_sym = dbarr_dx(x,xd,xdd,obs_vals,k);
dbarr_dt_sym = dbarr_dt(x,xd,xdd,obs_vals,k);

err_dx = dbarr_dx_ana-dbarr_dx_sym
err_dt = dbarr_dt_ana-dbarr_dt_sym

%%
% test = pino_FK(urdf_filename,x(1:NB,:))
% 
% % %% Check NM symbolically
% % NM_expr = NM_2p_cm(x(1,:)',x(2,:)',x(3,:)',x(4,:)',...
% %                    xd(1,:)',xd(2,:)',xd(3,:)',xd(4,:)',...
% %                    xdd(1,:)',xdd(2,:)',xdd(3,:)',xdd(4,:)',k);
% % 
% % %% Compare symbolic NM to Pinnochio NM
% % tic
% L_sym = L_2p_cm_barr2(x,xd,xdd,obs_vals,[],k)
% 
% NM = get_NM_barrier_pino(urdf_filename, x, xd, xdd, k, NB, jtype,...
%                             Xtree, parent, I, transmissionInertia,obs_vals,...
%                             barr,dbarr_dx_ana,dbarr_dt_ana);
% 
% NM_sym = NM_2p_cm_barr_ram(x,xd,xdd,obs_vals,k);
% 
% err = NM - NM_sym'


%% Test when in barrier

x = [1.5708;0;0;0];
xd = [6.3246;-25.1327;0;0];
xdd = [44.8876;-226.1947;0;0];
obs_vals = [0;1.5;0.5000;0];

FK_func = @(x)[cos(x(1)) + cos(x(1)+x(2));
        sin(x(1)) + sin(x(1)+x(2))];

dFK_dx_func = @(x)[- sin(x(2) + x(1)) - sin(x(1)), cos(x(2) + x(1)) + cos(x(1)); -sin(x(2) + x(1)), cos(x(2) + x(1))];
tau = 1e-2;

barr_func = @(FK_n) (1 + exp((obs_vals(3).^2 - ((obs_vals(1:2)-FK_n).'*(obs_vals(1:2)-FK_n)) )/tau));

barr_sym = barr_2p_barr_ram(x,xd,xdd,obs_vals,k);

dbarr_dx_ana_func = @(FK_n) [2/tau*dFK_dx*((obs_vals(1:2)-FK_n))*(barr-1);zeros(NB,1)];
dbarr_dt_ana_func = @(dbarr_dx_ana,xd) dbarr_dx_ana.'*xd;

dbarr_dx_sym = dbarr_dx(x,xd,xdd,obs_vals,k);
dbarr_dt_sym = dbarr_dt(x,xd,xdd,obs_vals,k);

FK_n = FK_func(x);
dbarr_dx_ana_n = dbarr_dx_ana_func(FK_n);
dbarr_dt_ana_n = dbarr_dt_ana_func(dbarr_dx_ana_n,xd);



err_dx = dbarr_dx_ana_n-dbarr_dx_sym
err_dt = dbarr_dt_ana_n-dbarr_dt_sym

M_sym = M_2p_cm_barr2(x,xd,xdd,obs_vals,k);
N_sym = N_2p_cm_barr2(x,xd,xdd,obs_vals,k);

p1_new_val = p1_new(x,xd,xdd,obs_vals,k);
p2_new_val = p2_new(x,xd,xdd,obs_vals,k);

% NM_recon = M_sym*k+N_sym;
NM_recon = p1_new_val + p2_new_val;

FK_info.FK = FK_func;
FK_info.dFK_dx_reshaped = dbarr_dx_ana_func;


[NM,N,M] = get_NM_barrier_pino(urdf_filename, x, xd, xdd, k, NB, jtype,...
                            Xtree, parent, I, transmissionInertia,obs_vals,...
                            barr,dbarr_dx_ana,dbarr_dt_ana);

NM_sym = NM_2p_cm_barr_ram(x,xd,xdd,obs_vals,k);
NM_sym2 = NM_2p_cm_barr_ram2(x,xd,xdd,obs_vals,k);

err = NM - NM_sym'
