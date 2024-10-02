function sym_lagr_gen_cm_NON_augmented(NB, folder_sym, mass_fn, cor_fn, gravity_fn)

    mass_func = str2func(string(mass_fn));
    cor_func = str2func(string(cor_fn));
    gravity_func = str2func(string(gravity_fn));
    
    x_s = sym('x', [2*NB, 1], 'real');
    xd_s = sym('x_d', [2*NB, 1], 'real');
    syms k real 
    syms scaling real
    
    G_diag = blkdiag(diag(k*ones(NB,1)),diag(ones(NB,1)));
    D_s = mass_func(1, 1, x_s(1:NB));
    Ce_s = cor_func(1, 1, x_s(1:NB), x_s(NB+1:2*NB));
    g_s = gravity_func(1, 1, x_s(1:NB));
    C_s = Ce_s * x_s(NB+1:2*NB) + g_s;
    
    % Fd = simplify([x_s((NB+1):end); D_s\(-C_s)]);
    % F =  [zeros(NB); inv(D_s)];

    Fd = scaling .* simplify([x_s((NB+1):end); D_s\(-C_s)]);

    % F = scaling .* [zeros(NB); inv(D_s)];
    % F_bar_inv = sym( zeros(2*NB, 2*NB) );
    % F_bar_inv(1 : NB, 1 : NB) = 1.0;
    % F_bar_inv(:, NB + 1 : 2 * NB) = F;

    F_bar_inv = blkdiag(eye(NB), (1/scaling) .* D_s);

    G = F_bar_inv' * G_diag * F_bar_inv;
    
    % G_inv = inv(G);
    L = (xd_s - Fd) .' * G * ( xd_s - Fd);

    pL_px = jacobian(L, x_s).';
    % Ginv_pL_px = G_inv * pL_px;
    pL_pxd = jacobian(L, xd_s).';
    
    fp = string(folder_sym) + "/" + "dL_dx_" + string(NB) + "link_arm_cm";
    matlabFunction(pL_px, 'File', fp, 'Vars', {x_s, xd_s, k, scaling});
    
    fp = string(folder_sym) + "/" + "dL_dxd_" + string(NB) + "link_arm_cm";
    matlabFunction(pL_pxd, 'File', fp, 'Vars', {x_s, xd_s, k, scaling});
end