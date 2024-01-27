function cout = aghf_barrier_pino(s, aps, D, D2, K, x0, xf, N, NB, urdf_fn, jtype, Xtree, ...
    parent, I, transmissionInertia,barr_func,dbarr_dx_func,FK_info)

% aps is a column vector whose elements are q1, q2, q1dot, q2dot
aps_helper = reshape( aps, N-1, NB * 2 );

% note aps_helper = [ q1 q2 q1_dot q2_dot ] but without the initial and final conditions
x = [ xf'; aps_helper; x0' ];
dx = D * x;
ddx = D2 * x;

% get_NM_pino gets an input matrices where each column is x at a certain time

ds = get_NM_barrier_pino_v2(urdf_fn, x.', dx.', ddx.', K, NB, jtype, Xtree, parent, I, transmissionInertia, ...
                            barr_func,dbarr_dx_func,FK_info);
ds = ds.';
ds_helper = [ ds(2:end-1,:) ];

cout = ds_helper(:);

end