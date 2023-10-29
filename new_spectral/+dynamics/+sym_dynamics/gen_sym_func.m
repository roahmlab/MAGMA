function gen_sym_func(g_v, min_link_no, max_link_no, mass_pos)
% to make things match with the urdf:
% mass_pos = 1.0 to match with the urdf for the single pendulum
% mass_pos = 0.5 for the other pendulums ?

% maybe there is a better way to direct where to store files
stk = dbstack; 
filepath = which(stk(1).file);
folder_store = filepath + "/+sym_generated";

% Careful, this will always overwrite
for ii = min_link_no : 1 : max_link_no
    fprintf("%d / %d\n", ii, max_link_no);
    dynamics.sym_dynamics.sym_dynamics_gen(ii, g_v, mass_pos, folder_store);
    % mass_fn = "D_" + string(ii) + "link_Ac_sg";
    % cor_fn = "C_" + string(ii) + "link_Ac_sg";
    % gravity_fn = "G_" + string(ii) + "link_Ac_sg";
    % sym_lagr_gen(ii, ii, folder_store, mass_fn, cor_fn, gravity_fn)
end

end
