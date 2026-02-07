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
% res = 0;
% for i = 1:length(x_max)
%     res = res + min(0, ((x(i) - x_max(i))^2-0.01^2)/((x(i) - x_max(i))^2-0.001^2));
% end
% res = 1 / ( (x_max - x).' * (x_max - x) );
% R = 0.01;
% r = 0.001;
% helper = abs(x - x_max);
% f_num = (helper - R^2;
% f_den = max(helper - r^2);
% f = f_num / f_den;
% res = 1 + 0.5 * (f - abs(f)) ^ 2;

% res = 1 + exp(-(x_max - x)/1e-1) + exp(-(x_max + x)/1e-1); % 1e-1 was chosen with great care
% res = sum(res);

%% box constraint barrier function
tau = 1e-18;
f = exp((abs(x) - x_max)/tau);
res = sum( 0.5 * (f + abs(f)));

%% forward kinematics barrier function
% tau = 1e-2;
% % % x1 = cos(x(1,:));
% % % y1 = sin(x(1,:));
% x2 = cos(x(1,:)) + cos(x(1,:)+x(2,:));
% y2 = sin(x(1,:)) + sin(x(1,:)+x(2,:));
% g = x_max(3,:).^2-((x2-x_max(1,:)).^2 + (y2 - x_max(2,:)).^2);
% 
% % 
% % % g = -((x2 - x_max(1,:)).^2 + (y2 - x_max(2,:)).^2 - 0.^2);
% % % % g = -(x_max.^2);
% % % 
% 
% res = exp(g/tau);

end

