function [u_all, u_real] = extract_point_control(x, xd, mass_func, cor_func, ...
    gravity_func, l_v, m_v)

% Extracts the control input according to the aghf paper.
% NOTE: this function is not vectorized.
% Inputs:
% ------
% x: (NB*2, 1) : (q, qd)

NB = numel(x) / 2;
q = x( 1 : NB );
qd = x( NB + 1 : 2 * NB );
[F_bar_inv, Fd] = get_F_bar_inv_F_d(q, qd, mass_func, cor_func, ...
    gravity_func, l_v, m_v);
u_all = F_bar_inv * (xd - Fd); % non-admissible controls
u_real = u_all( NB + 1 : end, :); % admissible controls

end

% 
% function [u_all, u_real] = extract_point_control(q, qd, qdd, mass_func, cor_func, ...
%     gravity_func, l_v, m_v)
% 
% % Extracts the control input according to the aghf paper.
% % NOTE: this function is not vectorized.
% % Inputs:
% % ------
% % x: (NB*2, 1) : (q, qd)
% 
% NB = numel(q);
% % NB = numel(x) / 2;
% % q = x( 1 : NB );
% % qd = x( NB + 1 : 2 * NB );
% xd = [qd; qdd];
% [F_bar_inv, Fd] = get_F_bar_inv_F_d(q, qd, mass_func, cor_func, ...
%     gravity_func, l_v, m_v);
% u_all = F_bar_inv * (xd - Fd); % non-admissible controls
% u_real = u_all( NB + 1 : end, :); % admissible controls
% 
% end