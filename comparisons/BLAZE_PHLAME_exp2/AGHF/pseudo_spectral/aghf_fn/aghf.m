function cout = aghf(s, aps, D, D2, K, x0, xf, N, NB)

% aps is a column vector whose elements are q1, q2, q1dot, q2dot
aps_helper = reshape( aps, N-1, NB * 2 );

% note aps_helper = [ q1 q2 q1_dot q2_dot ] but without the initial and final conditions
x = [ xf'; aps_helper; x0' ];
dx = D * x;
ddx = D2 * x;

% evaluate the PDE at each of the chebnodes

%  This is ugly
if NB == 2
    ds = NM_2p( x(:,1), x(:,2), x(:,3), x(:,4), ...
        dx(:,1),dx(:,2),dx(:,3),dx(:,4),...
        ddx(:,1),ddx(:,2),ddx(:,3),ddx(:,4), K );
elseif NB == 3
    ds = NM_3p( x(:,1), x(:,2), x(:,3), x(:,4), x(:,5), x(:, 6), ...
        dx(:,1),dx(:,2),dx(:,3),dx(:,4),dx(:,5),dx(:,6),...
        ddx(:,1),ddx(:,2),ddx(:,3),ddx(:,4),ddx(:,5),ddx(:,6), ...
        K );
end

ds_helper = [ ds(2:end-1,:) ];

cout = ds_helper(:);

end
