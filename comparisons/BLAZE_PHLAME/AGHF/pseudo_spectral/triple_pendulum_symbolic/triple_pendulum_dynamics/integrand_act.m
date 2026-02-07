function act = integrand_act( t, qfunc, x, dx, K )

% evaluation of x at t
x1 = (apply_func_to_vector(qfunc,t) * chebinterp(x(:,1)));
x2 = (apply_func_to_vector(qfunc,t) * chebinterp(x(:,2)));
x3 = (apply_func_to_vector(qfunc,t) * chebinterp(x(:,3)));
x4 = (apply_func_to_vector(qfunc,t) * chebinterp(x(:,4)));
x5 = (apply_func_to_vector(qfunc,t) * chebinterp(x(:,5)));
x6 = (apply_func_to_vector(qfunc,t) * chebinterp(x(:,6)));

% evaluation of dx at t
dx1 = (apply_func_to_vector(qfunc,t) * chebinterp(dx(:,1)));
dx2 = (apply_func_to_vector(qfunc,t) * chebinterp(dx(:,2)));
dx3 = (apply_func_to_vector(qfunc,t) * chebinterp(dx(:,3)));
dx4 = (apply_func_to_vector(qfunc,t) * chebinterp(dx(:,4)));
dx5 = (apply_func_to_vector(qfunc,t) * chebinterp(dx(:,5)));
dx6 = (apply_func_to_vector(qfunc,t) * chebinterp(dx(:,6)));


act = L_3p(x1,x2,x3,x4,x5,x6,dx1,dx2,dx3,dx4,dx5,dx6,K);


