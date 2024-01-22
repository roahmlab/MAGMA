function res = state_constraint_bf(x_max, x)

% x_max is a colunmn vector with the maximum magnitude
% for each of the states
% x_max(1) maximum magnitude of control for the first
% state
% x_max: (Nact, 1) : maximum magnitude of state
% x: (Nact, 1) : current control for each state

% verify that the vectorized math makes sense
% res = 1 + 1 / ( (x_max - x).' * (x_max - x) );

% % res = 1 + exp(-(x_max - x)/1e-1) + exp(-(x_max + x)/1e-1); % 1e-1 was chosen with great care
% % res = sum(res);
% tau = 1e-2;
% f = exp((abs(x) - x_max)/tau);
% % res = 1 + sum(f);
% res = sum( 0.5 * (f + abs(f)));


% verify that the vectorized math makes sense
% res = 1 + 1 / ( (x_max - x).' * (x_max - x) );

% res = 1 + exp(-(x_max - x)/1e-1) + exp(-(x_max + x)/1e-1); % 1e-1 was chosen with great care
% res = sum(res);
% tau = 1e-18;
tau = 1e-2;
f = exp((abs(x) - x_max)/tau);
% res = 1 + sum(f);
res = sum( 0.5 * (f + abs(f)));

end
        
