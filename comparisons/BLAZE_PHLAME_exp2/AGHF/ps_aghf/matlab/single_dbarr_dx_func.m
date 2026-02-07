function dbarr_dx_val = single_dbarr_dx_func(obstacle_position, dFK_dx, tau, ...
    fk_value, NB, barr_value)
    % returns an ( 2*NB, 1) vector
    dif_vec = obstacle_position - fk_value;
    dbarr_dx_val = [ 2 / tau * dFK_dx * dif_vec * (barr_value-1); zeros(NB, 1)];
end