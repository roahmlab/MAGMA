function act = integrand_actMINE( t, qfunc, x, dx,u_vars, k, k_cons, c_cons, L_fun, ...
    scaling )

% evaluation of x at t
x1 = (apply_func_to_vector(qfunc,t) * chebinterp(x(:,1)));
x2 = (apply_func_to_vector(qfunc,t) * chebinterp(x(:,2)));
x3 = (apply_func_to_vector(qfunc,t) * chebinterp(x(:,3)));
x4 = (apply_func_to_vector(qfunc,t) * chebinterp(x(:,4)));

% evaluation of dx at t
dx1 = (apply_func_to_vector(qfunc,t) * chebinterp(dx(:,1)));
dx2 = (apply_func_to_vector(qfunc,t) * chebinterp(dx(:,2)));
dx3 = (apply_func_to_vector(qfunc,t) * chebinterp(dx(:,3)));
dx4 = (apply_func_to_vector(qfunc,t) * chebinterp(dx(:,4)));
%interpolate da multipliers
u_t = (apply_func_to_vector(qfunc,t) * chebinterp(u_vars(:,1)));
% act = L_2p(x1,x2,x3,x4,dx1,dx2,dx3,dx4,K);
act = L_fun([x1; x2; x3; x4], [dx1; dx2; dx3; dx4],u_t, k, scaling, k_cons, ...
    c_cons);
end