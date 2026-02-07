% Example script for getting the N for the AGHF

%% Verify NM with barrier match NM without when barrier isn't violated
close all; clear; clc;

% choose Nt random configurations that don't violate the barrier function
NB = 2;
% Nt = 2;
% x = 10*rand(2*NB, Nt);
% xd = 10*rand(2*NB, Nt);
% xdd = 10*rand(2*NB, Nt);

Nt = 2;
x = 10*rand(2*NB, Nt);
xd = 10*rand(2*NB, Nt);
xdd = 10*rand(2*NB, Nt);

%manually satisfy dynamics
xd(1:2,:) = x(3:4,:);
xdd(1:2,:) = xd(3:4,:);

tau = rand(NB, Nt);
x_max = 100*ones(2*NB, Nt);
k = 10000;

NM_barr_sym = 0.5*NM_2p_cm_barr_shaped(x,xd,xdd,x_max,k)
NM = NM_2p_cm(x(1,:)',x(2,:)',x(3,:)',x(4,:)',...
                   xd(1,:)',xd(2,:)',xd(3,:)',xd(4,:)',...
                   xdd(1,:)',xdd(2,:)',xdd(3,:)',xdd(4,:)',k);
NM_ces = NM_2p(x(1,:)',x(2,:)',x(3,:)',x(4,:)',...
                   xd(1,:)',xd(2,:)',xd(3,:)',xd(4,:)',...
                   xdd(1,:)',xdd(2,:)',xdd(3,:)',xdd(4,:)',k)

err = NM_barr_sym - NM'

% Evaluate Barrier function size
barr = barr_states_2p_barr(x, xd, xdd, x_max);

%% Verify NM with barrier function actually makes NM go to infinity

x = 1000*rand(2*NB, Nt);

NM_barr_sym = 0.5*NM_2p_cm_barr_shaped(x,xd,xdd,x_max,k)
NM = NM_2p_cm(x(1,:)',x(2,:)',x(3,:)',x(4,:)',...
                   xd(1,:)',xd(2,:)',xd(3,:)',xd(4,:)',...
                   xdd(1,:)',xdd(2,:)',xdd(3,:)',xdd(4,:)',k);

% Evaluate Barrier function size
barr = barr_states_2p_barr(x, xd, xdd, x_max)