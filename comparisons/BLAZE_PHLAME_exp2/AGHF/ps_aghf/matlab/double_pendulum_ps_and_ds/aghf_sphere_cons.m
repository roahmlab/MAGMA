function cout = aghf_sphere_cons(s, aps, D, D2, k, k_cons, x0, xf, N, NB, obs_mat)

% aps is a column vector whose elements are q1, q2, q1dot, q2dot
aps_helper = reshape( aps, N-1, NB * 2 );

% note aps_helper = [ q1 q2 q1_dot q2_dot ] but without the initial and final conditions
x = [ xf'; aps_helper; x0' ];
dx = D * x;
ddx = D2 * x;

ds = get_nmt_sphere_cons(k, k_cons, x(:,1), x(:,2), x(:,3), x(:,4), ...
    dx(:,1),dx(:,2),dx(:,3),dx(:,4),...
    ddx(:,1),ddx(:,2),ddx(:,3),ddx(:,4),  obs_mat);


ds_helper = [ ds(2:end-1,:) ];
cout = ds_helper(:);

end