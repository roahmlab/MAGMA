function res = control_constraint_bf(u_max, u)
    
% u_max is a colunmn vector with the maximum magnitude
% for each of the joints
% u_max(1) maximum magnitude of control for the first
% joint
% u_max: (Nact, 1) : maximum magnitude of control
% u: (Nact, 1) : current control for each joint

% verify that the vectorized math makes sense
% res = 1 + 1 / ( (u_max - u).' * (u_max - u) );

% res = 1 + exp(-(u_max - u)/1e-1) + exp(-(u_max + u)/1e-1); % 1e-1 was chosen with great care
% res = sum(res);
tau = 1e-2;
f = exp((abs(u) - u_max)/tau);
res = 1 + sum( 0.5 * (f + abs(f)));
end
