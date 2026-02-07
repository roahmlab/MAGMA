function act = integrand_act( t, qfunc, x, dx, K, cons, x_max )

if(nargin<6)
    cons = 0;
end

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

if( cons )
    act = L_2p(x1,x2,x3,x4,dx1,dx2,dx3,dx4,K);
else
    in1 = [x1; x2; x3; x4 ];
    in2 = [dx1; dx2; dx3; dx4 ];
    act = L_2p_cm_barr(in1,in2,[],x_max,[],K);
end


