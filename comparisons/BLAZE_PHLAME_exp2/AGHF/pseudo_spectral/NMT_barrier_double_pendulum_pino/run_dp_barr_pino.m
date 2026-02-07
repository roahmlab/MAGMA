function [tau, sol, t_solve] = run_dp_barr_pino(NB, x0, xf, s_max, K, N, abs_tol, rel_tol, urdf_fn, ...
    output, barr_func, dbarr_dx_func, FK_info, init_aps)

s_span = [0, s_max];

%% compute the chebyshev nodes, differentiation matrix, truncated moments, 
%  and cheb poly evaluation on chebnodes
chebnodes = (cos( pi * (0:N)/N))'; %% note this is how our state vector is organized so the time 1 is the first point and time -1 is the last point
D = chebdiff(chebnodes,N); %% this is used to compute the first derivative
D2 = D^2; %% use this to compute the second derivative

% get parameters from the urdf

% make sure this is global path
urdf_fn = which(urdf_fn);
% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_fn);
jtype = model.jtype;
Xtree = model.Xtree;
parent = model.parent;
I = model.I;
transmissionInertia = repmat({0},1,NB);

%% helper functions for plotting and evaluating actional functional in chebyshev basis
syms r % time
syms c [N, 1] %
% these are all the integrals, note we are including the integration
% constant as well to make the mat function easy to use
q = matlabFunction(chebyshevT([ 0 : N ], r));

if output == 0
    options = odeset('Stats','on', 'AbsTol', abs_tol, 'RelTol', rel_tol);
elseif output == 1
    output_lam = @(s, aps, flag)  output_aghf_NMT_barr(s, aps, flag, q, D, D2, K, x0, xf, ...
        N, NB, chebnodes, urdf_fn, jtype, Xtree, ...
        parent, I, transmissionInertia, barr_func, dbarr_dx_func, FK_info);
    options = odeset('AbsTol', abs_tol, 'RelTol', rel_tol, 'OutputFcn', output_lam);
else
    fprintf("output value %d not supported. ", output)
end

% do the actual integration
tic;
lam_fun = @(s, aps) aghf_pino_NMT_barr(s, aps, D, D2, K, x0, xf, N, NB, ...
    urdf_fn, jtype, Xtree, parent, I, transmissionInertia, barr_func, ...
    dbarr_dx_func, FK_info);
[ tau, sol ] = ode15s(lam_fun, s_span, init_aps(:), options);
t_solve = toc;

end



















