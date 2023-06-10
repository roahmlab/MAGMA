function funs = makefuns_aghf
    funs.ode_func=@ode_func;
    funs.func_bc=@func_bc;
    funs.func_pde=@func_pde;
    funs.get_pL_py=@get_pL_py;
    funs.get_pL_py_ein=@get_pL_py_ein;
    funs.func_pde_ein=@func_pde_ein;
end

function dxdt = ode_func(t, x, U, t_stack, n, model, B)
    q = x(1 : n);
    qd = x(n + 1 : 2 * n);

    %getting the right u (each iteration takes about 0.14ms)
    if t == t_stack(end)
        index_stack = find(t_stack>=t);
    else
        index_stack = find(t_stack>t);
    end
    index = index_stack(1)-1;
    
    u = U(:, index);
    [M, C, ~, ~] = differentiate_FDcrb(model, q, qd);
    qdd = M \ (B*u - C);
    dxdt = [qd; qdd];
end

function [pl, ql, pr, qr] = func_bc(tl, xl, tr, xr, s, Y0, Yf)
    state_size = length(Y0);
    pl = xl-Y0;
    ql = zeros(state_size, 1);
    pr = xr-Yf;
    qr = zeros(state_size, 1);
end

function [c, f, a] = func_pde(t, s, y, DyDt, G, model, n, m, B)
    q = y(1 : n);
    qd = y(n+1 : 2 * n);
    u = y(2*n + 1 : end);

    % qdd = DyDt(n+1 : 2 *n); % bug?
    ud = DyDt(2*n + 1 : end);
    [M, C, dM_dq, dC_dx] = differentiate_FDcrb(model, q, qd);
    % qdd = M \ (B*u - C);
    % qdd =  M \ (B*u - C);
    F_d = zeros(2*n + m, 1);
    F_d(1 : n) = qd;
    qdd = M \ (B*u - C);
    F_d(n + 1 : 2 * n) = M \ (B*u - C);

    pL_pyd = G*(DyDt - F_d);
    y_dot = DyDt;
    pL_py = get_pL_py(M, C, dM_dq, dC_dx, n, m, B, qd, qdd, u, ud, G, y_dot);
    
 
    c = diag(G);
    f = pL_pyd;
    a = -pL_py;
    % error
    % a = pL_py;
end

function [c, f, a] = func_pde_ein(t, s, y, DyDt, G, model, n, m, B)
    q = y(1 : n);
    qd = y(n+1 : 2 * n);
    u = y(2*n + 1 : end);

    % qdd = DyDt(n+1 : 2 *n); % bug?
    ud = DyDt(2*n + 1 : end);
    [M, C, dM_dq, dC_dx] = differentiate_FDcrb(model, q, qd);
    % qdd = M \ (B*u - C);
    % qdd =  M \ (B*u - C);
    F_d = zeros(2*n + m, 1);
    F_d(1 : n) = qd;
    qdd = M \ (B*u - C);
    F_d(n + 1 : 2 * n) = M \ (B*u - C);

    pL_pyd = G*(DyDt - F_d);
    y_dot = DyDt;
    pL_py = get_pL_py_ein(M, C, dM_dq, dC_dx, n, m, B, qd, qdd, u, ud, G, y_dot);
    
 
    c = diag(G);
    f = pL_pyd;
    a = -pL_py;
    % error
    % a = pL_py;
end

function pL_py = get_pL_py(M, C, dM_dq, dC_dx, n, m, B, qd, qdd, u, ud, G, y_dot)
    % M: intertia matrix
    % C: coriolis term
    % dM_dq: partial of inertia matrix with respect to q
    % dC_dx: partial of C with respect to x
    % n : dimension of q (number of joints)
    % m : dimension of u(number of control signals)
    % B: 
    % lambda: 
    % q: 
    % qd: 
    % qdd: 
    % u: 
    % ud: 
    % Note:
    % y = [q; qd; u], dim(y) = 2*n + m
    % x = [q; qd]
    
    pF_d_py = zeros(2*n + m, 2*n+m);
    if isa(qd(1), 'sym')
        pF_d_py = sym(pF_d_py);
    end

    pF_d_py(1 : n, n + 1 : 2 * n) = eye(n);

    % Block Z
    dC_dy = zeros(n, 2*n + m);
    if isa(qd(1), 'sym')
        dC_dy = sym(dC_dy);
    end
    
    dC_dy(:, 1 : 2*n) = dC_dx;
    Minv = inv(M);
    Minv_t = tensor(Minv);
    dMdq_t = tensor(dM_dq);
    C_t = tensor(C);   

    % Z_2
    % z2_2
    % z2_2 = Minv * dC_dy;
    z2_2 = M \ dC_dy;
    % z2_1
    pMinv_pq = ttt(-Minv_t, ttm(dMdq_t, Minv, 2), 1);
    pMinv_py = zeros(n, n, 2*n+m);
    pMinv_py(:, :, 1 : n) = pMinv_pq;
    % z2_1_t = ttt(tensor(pMinv_py), C_t, 1);
    z2_1_t = ttv(tensor(pMinv_py), C, 1);
    z2_1 = zeros(n, 2*n+m);
    z2_1 = z2_1_t;
    % z2    
    z2 = z2_1 + z2_2;

    % Z_1
    % z1_1 = double(squeeze( ttt(tensor(pMinv_py), tensor(B*u), 1) ));
    z1_1 = double(ttv(tensor(pMinv_py), B*u, 1));
    pu_py = zeros(m, 2*n + m);
    pu_py(:, 2*n+1: 2*n +m) = eye(m);
    % z1_2 = Minv * B * pu_py;
    z1_2 = M \ (B * pu_py);

    % Z
    z1 = z1_1 + z1_2;
    Z = z1 - z2;
    pF_d_py(n+1 : 2 * n, :) = Z;

    % now the other components to obtain pL_py, L the lagrangian
    F_d = zeros(2*n + m, 1);
    F_d(1 : n) = qd;
    % F_d(n+1 : 2 * n) = Minv * (B*u - C);
    F_d(n+1 : 2 * n) = M \ (B*u - C);
    
    % y_dot = [qd; qdd; ud];
    p1 = (pF_d_py.') * G * F_d;
    p2 = (F_d.') * G * pF_d_py;
    p2 = p2.';
    p3 = -2 * (pF_d_py.') * G * y_dot;
    
    pL_py = p1 + p2 + p3; % check why p2 is requiring a transpose    
end

function pL_py = get_pL_py_ein(M, C, dM_dq, dC_dx, n, m, B, qd, qdd, u, ud, G, y_dot)
    % same as get_pL_py but using einstein summation

    pF_d_py = zeros(2*n + m, 2*n+m);
    pF_d_py(1 : n, n + 1 : 2 * n) = eye(n);

    % Block Z
    dC_dy = zeros(n, 2*n + m);
    
    dC_dy(:, 1 : 2*n) = dC_dx;
    Minv = inv(M);

    % Z_2

    % z2_2
    z2_2 = Minv * dC_dy;

    % z2_1
    pMinv_pq = einsum(-Minv, einsum(dM_dq, Minv, 'ijk,jl->ilk'), 'li,ijk->ljk');
    pMinv_py = zeros(n, n, 2*n+m);
    pMinv_py(:, :, 1 : n) = pMinv_pq;
    z2_1 = einsum(pMinv_py, C, 'ijk,il->jkl');

    % z2    
    z2 = z2_1 + z2_2;

    % Z_1
    z1_1 = einsum(pMinv_py, B*u, 'ijk,il->jkl');

    pu_py = zeros(m, 2*n + m);
    pu_py(:, 2*n+1: 2*n +m) = eye(m);
    % z1_2 = M \ (B * pu_py);
    z1_2 = Minv * (B * pu_py);
    

    % Z
    z1 = z1_1 + z1_2;
    Z = z1 - z2;
    pF_d_py(n+1 : 2 * n, :) = Z;

    % now the other components to obtain pL_py, L the lagrangian
    F_d = zeros(2*n + m, 1);
    F_d(1 : n) = qd;
    F_d(n+1 : 2 * n) = Minv * (B*u - C);
    % F_d(n+1 : 2 * n) = M \ (B*u - C);
    
    % y_dot = [qd; qdd; ud];
    p1 = (pF_d_py.') * G * F_d;
    p2 = (F_d.') * G * pF_d_py;
    p2 = p2.';
    p3 = -2 * (pF_d_py.') * G * y_dot;
    
    pL_py = p1 + p2 + p3; % check why p2 is requiring a transpose     
end