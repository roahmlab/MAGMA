close all; clear; clc;

G = 9.81;
min_link_no = 1;
max_link_no = 1;
% mass_pos = 0.5; 
mass_pos = 1.0; % using this for the single pendulum
% folder_store = 'sym_generated';
folder_store = '/home/cesarramos/repos/AGHF/aghf_c/urdf_aghf/n_link/sym_generated';

% Careful, this will always overwrite
for ii = min_link_no : 1 : max_link_no
    fprintf("%d / %d\n", ii, max_link_no);
    sym_dynamics_gen(ii, G, mass_pos, folder_store);
    mass_fn = "D_" + string(ii) + "link_Ac_sg";
    cor_fn = "C_" + string(ii) + "link_Ac_sg";
    gravity_fn = "G_" + string(ii) + "link_Ac_sg";
    sym_lagr_gen(ii, ii, folder_store, mass_fn, cor_fn, gravity_fn)
end
