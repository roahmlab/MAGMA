clear all;
clc;
close all;

% load our urdf
% load bz urdf
% call rnea for random q, qd, qdd
% make sure they are the same
% if not, ...

fp_urdf_me = '/home/cesarramos/repos/AGHF/AGHF_comparisons/urdfs/dpend_v6.urdf';
fp_urdf_bz = '/home/cesarramos/repos/AGHF/AGHF_comparisons/urdfs/pendulums/pen-2.urdf';
NB = 2;
Nt = 1000;

q = rand(NB, Nt);
qd = rand(NB, Nt);
qdd = rand(NB, Nt);
u = rand(NB, Nt);


Qdd_me = differentiate_FDab_mex(fp_urdf_me, q, qd, u);
Qdd_bz = differentiate_FDab_mex(fp_urdf_bz, q, qd, u);

norm(Qdd_me - Qdd_bz)

% they look the same