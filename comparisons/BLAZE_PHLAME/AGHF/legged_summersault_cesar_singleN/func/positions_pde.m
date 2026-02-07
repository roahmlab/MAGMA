function dxdt = positions_pde(t,y,t_arr,dx)
    %dynamics function used in forward simulatuon to get the posistion states from a set of 
    dxdt = spline(t_arr, dx, t);

end