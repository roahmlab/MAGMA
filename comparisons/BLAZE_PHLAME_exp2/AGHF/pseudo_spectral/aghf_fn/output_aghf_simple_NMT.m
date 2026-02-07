function status = outputaghf_simple_NMT(s, aps, flag, q, D, D2, K, x0, xf, ...
    N, NB, chebnodes, urdf_fn, jtype, Xtree, ...
    parent, I, transmissionInertia)

if( isempty(flag) )

    % aps is a column vector whose elements are q1, q2, q1dot, q2dot
    aps_helper = reshape( aps, N-1, NB * 2 );

    % note aps_helper = [ q1 q2 q1_dot q2_dot ] but without the initial and final conditions
    x = [ xf'; aps_helper; x0' ];
    dx = D * x;
    ddx = D2 * x;

    % evaluate the PDE at each of the chebnodes
    % ds = NM_2p( x(:,1), x(:,2), x(:,3), x(:,4), ...
    %     dx(:,1),dx(:,2),dx(:,3),dx(:,4),...
    %     ddx(:,1),ddx(:,2),ddx(:,3),ddx(:,4), K );
    % ds_helper = [ ds(2:end-1,:) ];
    ds = get_NMT_pino(urdf_fn, x.', dx.', ddx.', K, NB, jtype, Xtree, parent, I, transmissionInertia);
    ds = ds.';
    ds_helper = [ ds(2:end-1,:) ];
    cout = ds_helper(:);


    % % int NGN accurate
    % integrand = @(t) integrand_NGN( t, q, ps, dps, D, D2, @mass_func, @cor_func, @gravity_func, 1, 1, K );
    % int_NGN = integral( integrand, chebnodes(end), chebnodes(1), 'RelTol', 1e-6, 'AbsTol', 1e-6, 'ArrayValued', true );
    %
    % % compute action functional accurately

    Act = integral( @(t) integrand_act( t, q, x, dx, K, urdf_fn ), ...
        chebnodes(end), chebnodes(1), 'RelTol', 1e-10, 'AbsTol', 1e-10, 'ArrayValue', true );
    % Act = integral( @(t) integrand_act( t, q, x, dx, K, urdf_fn ), ...
    %     chebnodes(end-1), chebnodes(2), 'RelTol', 1e-10, 'AbsTol', 1e-10, 'ArrayValue', true );
    % Act = 0;


    % Act = integral( @(t) integrand_act( t, q, ps, dps, D, D2, @mass_func, @cor_func, @gravity_func, 1, 1, K ), chebnodes(end), chebnodes(1), 'RelTol', 1e-10, 'AbsTol', 1e-10, 'ArrayValued', true );
    % % Act = eval_act(ps, dps, D * dps, @gravity_func, 1, 1 );

    % fprintf('Time step = %f, Action Function = %f, int NGN = %f, cout = %f \n', s, Act, int_NGN, norm(cout(2:end))  );
    fprintf('Time step = %f, Action Function = %f, cout = %f \n', s, Act, norm(cout)  );


end

status = 0;

end