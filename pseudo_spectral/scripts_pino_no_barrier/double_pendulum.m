clear all;
close all;
clc;
% restoredefaultpath;




addpath("cheb_helper_functions/");
addpath("aghf_fn/");
addpath('/home/cesarramos/repos/AGHF/AGHF_comparisons/urdfs/');
addpath(genpath('/home/cesarramos/repos/AGHF/AGHF_pinnochio/'));

%% Parameters
NB = 2;
x0 = [-pi/2; 0; 0; 0]; % initial angle and velocity at t = -1
xf = [ pi/2; 0; 0; 0];
s_max = 1;
K = 1e5;
N = 11;
abs_tol = 1e-10;
rel_tol = 1e-10;
urdf_fn = 'dpend_v6.urdf';
output = 0;
dt = 1e-2;
aghf_rhs_func = @aghf_pino;

[tau, sol_uns, t_solve_uns, D, D2] = run_aghf_pino(NB, x0, xf, s_max, K, N, ...
    abs_tol, rel_tol, urdf_fn, output, aghf_rhs_func);
fprintf("Time to solve unscaled: %f \n", t_solve_uns);

t = (-1:dt:1)';
syms r % time
syms c [N, 1] %
% these are all the integrals, note we are including the integration
% constant as well to make the mat function easy to use
q = matlabFunction(chebyshevT([ 0 : N ], r));
q_mat = apply_func_to_vector(q, t);

aps = sol_uns(end,:)';

% aps is a column vector whose elements are q1, q2, q1dot, q2dot
aps_helper = reshape( aps, N-1, NB * 2 );
% note aps_helper = [ q1 q2 q1_dot q2_dot ] but without the initial and final conditions
x = [ xf'; aps_helper; x0' ];


figure; 
for ii = 1 : 2 * NB
    subplot(2,NB,ii); plot( t, q_mat * chebinterp(x(:,ii))); hold on;
end
hold off;

%% Scale the solution: scale qds
scaled_X = zeros(numel(t), 2 * NB);
time_factor = 2;
t_sc = (-1 : dt : 1)' .* time_factor;
for ii = 1 : 2 * NB
    scaled_X(:, ii) = q_mat * chebinterp(x(:,ii));
end

% scaled velocities
scaled_X(:, NB + 1 : 2 * NB) = (1 / time_factor) .* scaled_X(:, NB + 1 : 2 * NB);
figure; 
for ii = 1 : 2 * NB
    subplot(2, NB,ii); 
    plot( t_sc, scaled_X(:, ii)); 
    hold on;
end
hold off;



%% now we do the same but time scaled

% time_factor seems like it should be 1/time_factor
% maybe have to scale the initial condition : the line
% time_factor = 2;
% aghf_rhs_scaled = @(...
%     s, aps, D, D2, K, x0, xf, N, NB, urdf_fn, jtype, Xtree, parent, I, transmissionInertia) ...
%     aghf_pino_scaled(s, aps, D, D2, K, x0, xf, N, NB, urdf_fn, jtype, Xtree, parent, I, transmissionInertia, time_factor);
% 
% [tau_sc, sol_sc, t_solve_sc, D_sc, D2_sc] = run_aghf_pino(NB, x0, xf, s_max, K, N, ...
%     abs_tol, rel_tol, urdf_fn, output, aghf_rhs_scaled, time_factor);
% fprintf("Time to solve: %f \n", t_solve_sc);
% 
% t_sc = (-1 : dt : 1)' .* time_factor;
% syms r % time
% syms c [N, 1] %
% % these are all the integrals, note we are including the integration
% % constant as well to make the mat function easy to use
% q_sc = matlabFunction(chebyshevT([ 0 : N ], r));
% q_mat_sc = apply_func_to_vector(q_sc, t_sc);
% 
% aps_sc = sol_sc(end,:)';
% 
% % aps is a column vector whose elements are q1, q2, q1dot, q2dot
% aps_helper_sc = reshape( aps_sc, N-1, NB * 2 );
% % note aps_helper = [ q1 q2 q1_dot q2_dot ] but without the initial and final conditions
% x_sc = [ xf'; aps_helper_sc; x0' ];
% 
% 
% figure; 
% for ii = 1 : 2 * NB
%     subplot(2,NB,ii); plot( t_sc, q_mat_sc * chebinterp(x_sc(:,ii))); hold on;
% end
% hold off;


%% plotting
% t = (-1:dt:1)';
% syms r % time
% syms c [N, 1] %
% % these are all the integrals, note we are including the integration
% % constant as well to make the mat function easy to use
% q = matlabFunction(chebyshevT([ 0 : N ], r));
% q_mat = apply_func_to_vector(q, t);
% 
% aps = sol_uns(end,:)';
% 
% % aps is a column vector whose elements are q1, q2, q1dot, q2dot
% aps_helper = reshape( aps, N-1, NB * 2 );
% % note aps_helper = [ q1 q2 q1_dot q2_dot ] but without the initial and final conditions
% x = [ xf'; aps_helper; x0' ];
% 
% 
% figure; 
% for ii = 1 : 2 * NB
%     subplot(2,NB,ii); plot( t, q_mat * chebinterp(x(:,ii))); hold on;
% end
% hold off;