function [tau, sol, t_solve] = run_double_pend_barr_pino(NB, x0, xf, s_max, K, N, abs_tol, rel_tol, urdf_fn,...
    output,obs_vals)

s_span = [0 s_max];

%% compute the chebyshev nodes, differentiation matrix, truncated moments, 
%  and cheb poly evaluation on chebnodes
chebnodes = (cos( pi * (0:N)/N))'; %% note this is how our state vector is organized so the time 1 is the first point and time -1 is the last point
D = chebdiff(chebnodes,N); %% this is used to compute the first derivative
D2 = D^2; %% use this to compute the second derivative

%% Use Ram's initial obstacle barrier function initial condition

init_ps(:,1) = linspace(xf(1),x0(1),N+1);
init_ps(:,2) = linspace(xf(2),x0(2),N+1);
init_ps(2:end-1,2) = pi/2;
init_dps(:,1) = linspace(xf(3),x0(3),N+1);
init_dps(:,2) = linspace(xf(4),x0(4),N+1);
% init_ps = reshape(init_ps_stacked,N+1,NB); % now the initial state for each component is a column vector 
% init_dps = D * init_ps; %% computing the derivative of the initial condition
init_aps = [ init_ps(2:end-1,:) init_dps(2:end-1,:) ]; %% now we've arranged it so that init_aps = [ q1 q2 q1_dot q2_dot ] without the initial conditions
init_aps = init_aps(:);

%% initial condition a straight line
% % init_ps = zeros(N+1, NB);
% % q0 = x0(1:NB);
% % qf = xf(1:NB);
% % for ii = 1 : N
% %     init_ps(ii, :) = qf + (q0 - qf) * (ii - 1) / (N - 1);
% % end
% 
% % init_x1 = linspace(xf(1), x0(1), numel(chebnodes) ).';
% % init_x2 = linspace(xf(2), x0(2), numel(chebnodes)).';
% % init_ps = [init_x1, init_x2];
% init_ps = [];
% for ii = 1 : NB
%     curr_init_x = linspace(xf(ii), x0(ii), numel(chebnodes)).';
%     init_ps = [init_ps, curr_init_x];
% end
% 
% init_dps = D * init_ps; % derivative of the initial condition
% init_aps = [ init_ps(2:end-1,:) init_dps(2:end-1,:) ]; 
% init_aps = init_aps(:);



%% get parameters from the urdf

% make sure this is global path
urdf_fn = which(urdf_fn);
% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_fn);
jtype = model.jtype;
Xtree = model.Xtree;
parent = model.parent;
I = model.I;
transmissionInertia = repmat({0},1,NB);

%% pass in barrier function info

FK_func = @(x) [cos(x(1,:)) + cos(x(1,:)+x(2,:));
        sin(x(1,:)) + sin(x(1,:)+x(2,:))];

dFK_dx_func = @(x) [- sin(x(2,:) + x(1,:)) - sin(x(1,:)), cos(x(2,:) + x(1,:)) + cos(x(1,:)); 
            -sin(x(2,:) + x(1,:)), cos(x(2,:) + x(1,:))];

dFK_dx_func_reshaped = @(x) [- sin(x(2,:) + x(1,:)) - sin(x(1,:)); cos(x(2,:) + x(1,:)) + cos(x(1,:)); 
            -sin(x(2,:) + x(1,:)); cos(x(2,:) + x(1,:))];
tau = 1e-2;

barr_func = @(FK_n) 1 + exp((obs_vals(3).^2 - ((obs_vals(1:2)-FK_n).'*(obs_vals(1:2)-FK_n)) )/tau);

dbarr_dx_func = @(FK_n,dFK_dx,barr) [2/tau*dFK_dx*((obs_vals(1:2)-FK_n))*(barr-1);zeros(NB,1)];

FK_info.FK = FK_func;
FK_info.dFK_dx = dFK_dx_func;
FK_info.dFK_dx_reshaped = dFK_dx_func_reshaped;
%% helper functions for plotting and evaluating actional functional in chebyshev basis
syms r % time
syms c [N, 1] %
% these are all the integrals, note we are including the integration
% constant as well to make the mat function easy to use
q = matlabFunction(chebyshevT([ 0 : N ], r));

if output == 1
    options = odeset('AbsTol', abs_tol, 'RelTol', rel_tol, 'OutputFcn', ...
        @(s,aps,flag) outputaghf(s, aps, flag, q, D, D2, K, x0, xf, N, ...
        NB, chebnodes, urdf_fn, jtype, Xtree, parent, I, transmissionInertia) );
elseif output == 0
    %options = odeset('AbsTol', 1e-10, 'RelTol', 1e-10 );
    options = odeset('Stats','on', 'AbsTol', abs_tol, 'RelTol', rel_tol);
elseif output == 2
    options = odeset('AbsTol', abs_tol, 'RelTol', rel_tol, 'OutputFcn', ...
        @(s,aps,flag) outputaghf_simple(s, aps, flag, q, D, D2, K, x0, xf, N, ...
        NB, chebnodes, urdf_fn, jtype, Xtree, parent, I, transmissionInertia) );
end

% do the actual integration
tic;
[ tau,  sol ] = ode15s( @(s, aps) aghf_barrier_pino(s, aps, D, D2, K, x0, xf, N, NB, ...
    urdf_fn, jtype, Xtree, parent, I, transmissionInertia,barr_func,dbarr_dx_func,FK_info), ...
    s_span,  init_aps(:), options);
t_solve = toc;

end