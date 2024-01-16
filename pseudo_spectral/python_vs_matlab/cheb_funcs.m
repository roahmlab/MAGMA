clear all;
close all;
clc;
% restoredefaultpath;




addpath("cheb_helper_functions/");
addpath("aghf_fn/");
addpath('/home/cesarramos/repos/AGHF/AGHF_comparisons/urdfs/');
addpath(genpath('/home/cesarramos/repos/AGHF/AGHF_pinnochio/'));

%%
% N_q = 5;
% chebnodes = cos(linspace(0, pi, N_q + 1));
% D = chebdiff(chebnodes, N_q);
% D
% 

% N = 5;
% chebnodes = cos(linspace(0, pi, N + 1));
% intmat = chebint(chebnodes, N);
% intmat

% vals = [0.1, 2, 3, 4, 5].';
% coeffs = chebinterp(vals);
% coeffs