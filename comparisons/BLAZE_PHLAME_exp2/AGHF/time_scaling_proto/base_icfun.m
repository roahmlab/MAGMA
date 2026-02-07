function xt_0 = base_icfun(t, X0, Xf, T)
    xt_0 = X0 + t * (Xf - X0) / T; % straight line connecting initial point to end point
end