
close all; clear; clc;

%add paths with symbolic fucntions for 2 link dynamics and extracted terms
%of the AGHF to verify correctness
addpath('../../aghf_c/urdf_aghf/urdf')

% urdf_filename = 'dpend_v6.urdf';
urdf_filename = 'kinova.urdf';
fp_urdf = which(urdf_filename);

NB = 7;
Nt = 1;
        % copyPointerToEigenVector(q, (double*)mxGetData(prhs[1]), model.nv, i * model.nv);
        % copyPointerToEigenVector(v, (double*)mxGetData(prhs[2]), model.nv, i * model.nv);
        % copyPointerToEigenVector(xdp1, (double*)mxGetData(prhs[3]), model.nv, i * model.nv);
        % copyPointerToEigenVector(xdp2, (double*)mxGetData(prhs[4]), model.nv, i * model.nv);

q = rand(NB, Nt);
v = rand(NB, Nt);
xdp1 = rand(NB, Nt);
xdp2 = rand(NB, Nt);
k = 1;

[dL_dx, dL_dxd] = AGHF_pdepe_terms(fp_urdf, q, v, xdp1, xdp2, k);