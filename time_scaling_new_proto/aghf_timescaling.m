function cout = aghf_timescaling(s, aps, D, D2, k, x0, xf, p, ...
    NB, rhs_fun, scaling)

aps_helper = reshape( aps, p-1, NB * 2 );

x = [ xf'; aps_helper; x0' ];
dx = D * x;
ddx = D2 * x;

ds = rhs_fun(x.', dx.', ddx.', k, scaling).';

ds_helper = [ ds(2:end-1,:) ];

cout = ds_helper(:);

end