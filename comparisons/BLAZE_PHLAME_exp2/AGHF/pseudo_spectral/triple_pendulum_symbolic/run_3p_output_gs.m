% Compute Lagrangian, Action function and cout for a solution.
function [X_t, Xd_t, actional_vector, norm_cout_vector] = run_3p_output_gs(NB, x0, xf, N, sol, rel_tol, ...
    abs_tol, K, tau)

% symbolic function to compute the basis
syms r % time
dt = 1e-2;
t = (-1:dt:1)';
q = matlabFunction(chebyshevT([ 0 : N ], r));
q_mat = apply_func_to_vector(q, t);

% each row of cout_matrix corresponds to a value of s
aps = sol(end,:)';
% aps is a column vector whose elements are q1, q2, q1dot, q2dot
aps_helper = reshape( aps, N-1, NB * 2 );

chebnodes = (cos( pi * (0:N)/N))'; %% note this is how our state vector is organized so the time 1 is the first point and time -1 is the last point
D = chebdiff(chebnodes,N); %% this is used to compute the first derivative
D2 = D^2; %% use this to compute the second derivative

% note aps_helper = [ q1 q2 q1_dot q2_dot ] but without the initial and final conditions
x = [ xf'; aps_helper; x0' ];
xd = D * x;

X_t = zeros(numel(t), 2 * NB);
for ii = 1 : 2 * NB
    X_t(:, ii) = q_mat *  chebinterp(x(:, ii));
end

% Xd
Xd_t = zeros(numel(t), 2 * NB);
for ii = 1 : 2 * NB
    Xd_t(:, ii) = q_mat * chebinterp(xd(:, ii));
end

% Compute actional_value, norm_cout for each value of tau ( each corresponds to each a value)
n_steps = size(sol, 1); % should be equal to numel(tau)
actional_vector = zeros(n_steps, 1);
norm_cout_vector = zeros(n_steps, 1);

for ii = 1 : n_steps
    curr_aps = sol(ii, :)';
    curr_aps_helper = reshape( curr_aps, N-1, NB * 2 );
    curr_x = [xf'; curr_aps_helper; x0'];
    dx = D * curr_x;
    ddx = D2 * curr_x;
    ds = NM_3p( curr_x(:,1), curr_x(:,2), curr_x(:,3), curr_x(:,4), curr_x(:,5), curr_x(:, 6), ...
        dx(:,1),dx(:,2),dx(:,3),dx(:,4),dx(:,5),dx(:,6),...
        ddx(:,1),ddx(:,2),ddx(:,3),ddx(:,4),ddx(:,5),ddx(:,6), ...
        K );
    ds_helper = [ ds(2 : end - 1, :) ];
    cout = ds_helper(:);
    Act = integral( @(t) integrand_act( t, q, curr_x, dx, K ), chebnodes(end), chebnodes(1), 'RelTol', rel_tol, 'AbsTol', abs_tol, 'ArrayValue', true );    
    actional_vector(ii) = Act;
    norm_cout_vector(ii) = norm(cout);
end


end