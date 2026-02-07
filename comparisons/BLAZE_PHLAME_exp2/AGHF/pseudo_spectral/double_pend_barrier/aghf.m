function cout = aghf(s, aps, D, D2, K, x0, xf, N, NB, cons, x_max)

if(nargin < 10)
    cons = 0;
end

% aps is a column vector whose elements are q1, q2, q1dot, q2dot
aps_helper = reshape( aps, N-1, NB * 2 );

% note aps_helper = [ q1 q2 q1_dot q2_dot ] but without the initial and final conditions
x = [ xf'; aps_helper; x0' ];
dx = D * x;
ddx = D2 * x;

% evaluate the PDE at each of the chebnodes
if(cons)
    ds = NM_2p_cm_barr_shaped(x',dx',ddx',x_max,K)';

    % ds2 = NM_2p( x(:,1), x(:,2), x(:,3), x(:,4), ...
    %     dx(:,1),dx(:,2),dx(:,3),dx(:,4),...
    %     ddx(:,1),ddx(:,2),ddx(:,3),ddx(:,4), K );

     % ds2 = NM_2p_cm( x(:,1), x(:,2), x(:,3), x(:,4), ...
     %    dx(:,1),dx(:,2),dx(:,3),dx(:,4),...
     %    ddx(:,1),ddx(:,2),ddx(:,3),ddx(:,4), K );
    % 
    % if( norm(ds - ds2 ) > 1e-8 )
    %     ds;
    % end
else
    % ds = NM_2p( x(:,1), x(:,2), x(:,3), x(:,4), ...
    %     dx(:,1),dx(:,2),dx(:,3),dx(:,4),...
    %     ddx(:,1),ddx(:,2),ddx(:,3),ddx(:,4), K );

    ds = NM_2p_cm( x(:,1), x(:,2), x(:,3), x(:,4), ...
        dx(:,1),dx(:,2),dx(:,3),dx(:,4),...
        ddx(:,1),ddx(:,2),ddx(:,3),ddx(:,4), K );
end


ds_helper = [ ds(2:end-1,:) ];

cout = ds_helper(:);

end
