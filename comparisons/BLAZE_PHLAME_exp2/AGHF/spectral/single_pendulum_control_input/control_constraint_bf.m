function res = control_constraint_bf(u_max, u)
    % u_max is a colunmn vector with the maximum magnitude
    % for each of the joints
    % u_max(1) maximum magnitude of control for the first
    % joint
    % u_max: (Nact, 1) : maximum magnitude of control
    % u: (Nact, 1) : current control for each joint
    
    % verify that the vectorized math makes sense
    % res = 1 + exp( (u_max - u).^2/(1e-6) ) % ram's idea
    % res = 1 + sum( 1 ./ ( u_max.^2 - u.^2 )); % ignore
    % res = 1 + 1 / ( (u_max - u).' * (u_max - u) ); % works until N=7
    res = 1 + exp(-(u_max - u)/1e-1) + exp(-(u_max + u)/1e-1); % 1e-1 was chosen with great care
    % res = abs(-(log(u+u_umax))+log(-u+u_umax)); % doesn't work
    % speed = u_max * 0.05 / 10;
    % res = exp(speed .* u.^2) - 1;
  
    
end
