function ut = pde_1(t, u)
    % problem parameters
    global ncall
    xl = 0.0;
    xu = 1.0; % x grid goes from 0.0 to 1.0
    % PDE
    n = length(u);
    dx2 = ((xu - xl) / (n - 1)) ^ 2;
    for ii = 1 : n
        if (ii == 1)
            ut(ii) = 0; % like an initial condition
        elseif (ii == n)
            ut(ii) = 2.0 * (u(ii - 1) - u(ii)) / dx2;
        else
            ut(ii) = (u(ii+1) - 2.0*u(ii) + u(ii-1)) / dx2; % chosen boundary condition
        end
    end
    ut = ut';
    % increment calls to pde_1
    ncall = ncall + 1;
end