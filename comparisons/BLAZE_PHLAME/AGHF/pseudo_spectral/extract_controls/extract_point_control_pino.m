function [u_all, u_real] = extract_point_control_pino(x, xd, urdf_fn)
% Inputs:
% ------
% x: (NB*2, 1) : (q, qd)
NB = numel(x) / 2;
xp1 = x( 1 : NB );
xp2 = x( NB + 1 : 2 * NB );
xdp1 = xd( 1 : NB );
xdp2 = xd( NB + 1 : 2 * NB );

[F_bar_inv, Fd] = AGHF_Fbar_inv_Fd_pinocchio(which(urdf_fn), ...
    xp1, xp2, xdp1, xdp2);
u_all = F_bar_inv * (xd - Fd); % non-admissible controls
u_real = u_all( NB + 1 : end, :); % admissible controls

end