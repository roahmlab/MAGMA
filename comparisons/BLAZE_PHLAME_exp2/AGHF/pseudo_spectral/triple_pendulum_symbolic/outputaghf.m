function status = outputaghf(s, aps, flag, q, D, D2, K, x0, xf, N, NB, chebnodes)

if ( isempty(flag) )
    % aps is a column vector whose elements are q1, q2, q1dot, q2dot
    aps_helper = reshape( aps, N-1, NB * 2 );

    % note aps_helper = [ q1 q2 q1_dot q2_dot ] but without the initial and final conditions
    x = [ xf'; aps_helper; x0' ];
    dx = D * x;
    ddx = D2 * x;
    
    % evaluate the PDE at each of the chebnodes
    ds = NM_3p( x(:,1), x(:,2), x(:,3), x(:,4), x(:,5), x(:, 6), ...
        dx(:,1),dx(:,2),dx(:,3),dx(:,4),dx(:,5),dx(:,6),...
        ddx(:,1),ddx(:,2),ddx(:,3),ddx(:,4),ddx(:,5),ddx(:,6), ...
        K );
    ds_helper = [ ds(2:end-1,:) ];
    cout = ds_helper(:);

    % % compute action functional accurately
    Act = integral( @(t) integrand_act( t, q, x, dx, K ), chebnodes(end), chebnodes(1), 'RelTol', 1e-10, 'AbsTol', 1e-10, 'ArrayValue', true );    
    fprintf('Time step = %f, Action Function = %f, cout = %f \n', s, Act, norm(cout)  );
end
status = 0;
end
