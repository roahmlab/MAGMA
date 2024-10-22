% Here we simulate two blocks sliding horizontally.
% There is friction between them.
% There is no friction between the ground and the bottom block.

close all; clc; clear all;

%%
m1 = 1;
m2 = 1;
mu = 0.2;
g = 9.81;

x0 = zeros(4, 1);
T = 10;
t_span = 0 : 0.1 : T;

% u_func = @(t) 10 * sin(t);
% u_func = @(t) 0;
u_func = @(t) u_func_com(t);
odefun_lam = @(t, y) odefun(t, y, m1, m2, mu, u_func, g);
[t, x_traj] = ode45(odefun_lam, t_span, x0);

% plot(t, x_traj)
figure;
for ii = 1 : 4
    subplot(2, 2, ii);
    plot(t, x_traj(:, ii));
    title("State x" + num2str(ii));
end

figure;
plot(t, x_traj(:, 1), "-", t, x_traj(:, 2), "*")

%% Helper functions
function u = u_func_com(t)
    if t < 5
        u = 10* sin(t);
    else
        u = 0;
    end
end

function dydt = odefun(t, y, m1, m2, mu, u_func, g)
    x1 = y(1);
    x2 = y(2);
    x1_dot = y(3);
    x2_dot = y(4);
    u_curr = u_func(t);
    f_max = mu * m2 * g;
    
    if x1_dot ~= 0
        a = 1;
    end

    if x1_dot ~= x2_dot
        % they slide!
        f = mu * m2 * g;
    else
        % they don't slide!
        f_pot = ( m2 * u_curr ) / ( m1 + m2 );
        if abs(f_pot) > f_max
            % they slide:
            f = f_max;
            fprintf("They slide! \n");
        else
            % they don't slide;
            f = f_pot;
        end
        
    end
    
    % correct direction for f
    if f ~= 0
        if (x1_dot == x2_dot) && ( x2_dot == 0 )
            % sliding together, vel=0
            f = abs(f) * sign(u_curr);
        elseif (x1_dot == x2_dot) && ( x2_dot ~= 0 )
            % sliding together
            f = abs(f) * sign(x1_dot);
        elseif x2_dot > x1_dot
            % relative sliding
            f = - abs( f ) * sign(x2_dot);
        else
            % relative sliding
            f = abs( f ) * sign(x2_dot);
        end
    end

    Fd = [x1_dot; x2_dot; -f/m1; f/m2];
    F = [0; 0; 1/m1; 0];

    dydt = Fd + F*u_curr;
    
    if any(dydt~=0)
        a = 1;
    end
end