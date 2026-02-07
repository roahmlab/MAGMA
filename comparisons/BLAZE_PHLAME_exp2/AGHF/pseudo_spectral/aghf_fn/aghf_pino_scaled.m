function cout = aghf_pino_scaled(s, aps, D, D2, K, x0, xf, N, NB, urdf_fn, jtype, Xtree, ...
    parent, I, transmissionInertia, time_factor)

% time_factor: time scaling factor

% aps is a column vector whose elements are q1, q2, ..., qNB, q1dot, q2dot, ..., qNBdot
aps_helper = reshape( aps, N-1, NB * 2 );

% note aps_helper = [ q1 q2 ... qNB q1dot q2dot ... qNBdot] but without the initial and final conditions
x = [ xf'; aps_helper; x0' ];
dx = D * x;
ddx = D2 * x;

% time scaled states
y = x;
dy = dx .* ( 1 / time_factor );
ddy = ddx .* ( 1 / (time_factor^2) );

ds = get_NM_pino(urdf_fn, y.', dy.', ddy.', K, NB, jtype, Xtree,  parent, I , transmissionInertia);
ds = ds.';
ds_helper = [ ds( 2 : end - 1, :) ];

cout = ds_helper(:);

    
end