close all;
clear all;
clc;

G = 9.81;
min_link_no = 1;
max_link_no = 5;
mass_pos = 0.5;
folder_store = './sym_generated';

for ii = min_link_no : 1 : max_link_no
    fprintf("%d / %d\n", ii, max_link_no);
    sym_dynamics_gen_CM(ii, G, mass_pos, folder_store);
    mass_fn = "D_" + string(ii) + "link_Ac_cm";
    cor_fn = "C_" + string(ii) + "link_Ac_cm";
    gravity_fn = "G_" + string(ii) + "link_Ac_cm";
    sym_lagr_gen_cm_NON_augmented(ii, folder_store, mass_fn, cor_fn, gravity_fn)
end