% Given a double pendulum with a tray and a rigid body fixed to it
% computes M(q), C(q, qd), G(q) from T and V

%%
clear all;
clc;
close all;

%% syms
syms m1 m2 mc l1 l2 g t d Ic mu_s radius 'real'
% syms q1_v q2_v q1d_v q2d_v q1dd_v q2dd_v 'real'

q_s = sym('q', [2, 1], 'real');
qd_s = sym('q_d', [2, 1], 'real');
qdd_s = sym('q_dd', [2, 1], 'real');

q1_v = q_s(1);
q2_v = q_s(2);
q1d_v = qd_s(1);
q2d_v = qd_s(2);

q_t = sym(zeros(2, 1));
qd_t = sym(zeros(2, 1));
qdd_t = sym(zeros(2, 1));
for ii = 1 : 2
    q_t(ii) = str2sym(['q', num2str(ii), '(t)']);
    qd_t(ii) = str2sym(['qd', num2str(ii), '(t)']);
    qdd_t(ii) = str2sym(['qdd', num2str(ii), '(t)']);
end

diff_vars = [];
% for ii = 1 : 2
%     diff_vars = [diff_vars; diff(q_t(ii), t, t)];
% end
for ii = 1 : 2
    diff_vars = [diff_vars; diff(q_t(ii), t)];
end
for ii = 1 : 2
    diff_vars = [diff_vars; diff(qd_t(ii), t)];
end

q_t_vars = [q_t; qd_t; qdd_t];
q_vars = [q_s; qd_s; qdd_s];
diff_vars = [q_t; diff_vars];

%% Positions in terms of the "O" coordinate frames

% Parameters that determine the position of the point mass of the links
% of the double pendulum
rel_pos_m1 = 1 / 2;
rel_pos_m2 = 1 / 2;

% Positions of CoM
r1 = (l1) * [cos(q1_v); sin(q1_v)];
r2 = r1 + (l2) * [cos(q1_v + q2_v); sin(q1_v + q2_v)];

r1_m = (l1 * rel_pos_m1) * [cos(q1_v); sin(q1_v)];
r2_m = r1 + (l2 * rel_pos_m2) * [cos(q1_v + q2_v); sin(q1_v + q2_v)];
p_c = r2;
r_c = r2 + d * [cos(q1_v + q2_v); sin(q1_v + q2_v)];


%% Derivatives of position

dt_r1_m = get_dt_expr(r1_m, q_t_vars, q_vars, diff_vars, t);
dt_r2_m = get_dt_expr(r2_m, q_t_vars, q_vars, diff_vars, t);
dt_rc = get_dt_expr(r_c, q_t_vars, q_vars, diff_vars, t);

dtt_r1_m = get_dt_expr(dt_r1_m, q_t_vars, q_vars, diff_vars, t);
dtt_r2_m = get_dt_expr(dt_r2_m, q_t_vars, q_vars, diff_vars, t);
dtt_rc = get_dt_expr(dt_rc, q_t_vars, q_vars, diff_vars, t);



%% Energy

T1 = 0.5 * m1 * (dt_r1_m.' * dt_r1_m);
T2 = 0.5 * m2 * (dt_r2_m.' * dt_r2_m);
T3 = 0.5 * mc * (dt_rc.' * dt_rc) + 0.5 * Ic * (q1d_v + q2d_v)^2;

V1 = m1 * g * r1_m(2);
V2 = m2 * g * r2_m(2);
V3 = mc * g * r_c(2);

T = T1 + T2 + T3;
V = V1 + V2 + V3;

%% Manipulator equations

% Mass matrix M(q) from kinetic energy
M = jacobian(jacobian(T, qd_s).', qd_s);
M = simplify(M);

% Gravity vector G(q) from potential energy
G = jacobian(V, q_s).';
G = simplify(G);

% Coriolis term
C = sym(zeros(2,2));
for k = 1:2
    for j = 1:2
        C(k, j) = 0;
        for i = 1:2
            % Christoffel symbols of the first kind
            C(k, j) = C(k, j) ...
                + (1/2) * (diff(M(k, j), q_s(i)) ...
                           + diff(M(k, i), q_s(j)) ...
                           - diff(M(i, j), q_s(k))) * qd_s(i);
        end
    end
end
C = simplify(C);

%% Rotation matrix from the "O" frame to the "C" frame(frame on the tray)
R_o_c = sym(zeros(3, 3));
R_o_c(1, 1) = sin(q1_v + q2_v);
R_o_c(1, 2) = -cos(q1_v + q2_v);
R_o_c(2, 1) = cos(q1_v + q2_v);
R_o_c(2, 2) = sin(q1_v + q2_v);
R_o_c(3, 3) = 1.0;

%% Computing the vertical constraint

% dtt_rc R^2 vector of acceleration of the center of mass of the cube
% express in the inertial frame

ineq_vertical = mc .* (R_o_c(1:2, 1:2) * dtt_rc);
ineq_vertical = -ineq_vertical(2);

%% Computing the slipping constraint

% Net force acting on the Cube's center of mass expressed in "O"
% coordinates
F_net = mc * dtt_rc;
% Net force expressed in cube coordinates
F_net_c = R_o_c(1:2, 1:2) * F_net;


ineq_slip = F_net_c(1)^2 - mu_s^2 * F_net_c(2)^2;

%% Computing the tipping constraint

d_o = ( R_o_c.' ) * [0; d; 0];

% moment acting on the surface of the block express in "C" coordinates
n_c = R_o_c * ([0; 0; Ic *(q1_v + q2_v)] + cross(d_o, [F_net; 0]) );
% idem but for force
f_c = R_o_c * (mc * [dtt_rc; 0]);

tip_num = cross([0; 1; 0], n_c);
tip_den = dot([0; 1; 0], f_c);

% NOTE: here we are assuming that the surface of the cube in contact is 
% a circle

ineq_tip = norm(tip_num/tip_den) - radius;
%% Helper functions
function dt_expr = get_dt_expr(expr, q_t_vars, q_vars, diff_vars, t)
    expr_f = subs(expr, q_vars, q_t_vars);
    dt_expr_f = diff(expr_f, t);
    dt_expr = subs(dt_expr_f, flip(diff_vars), flip(q_vars));
    dt_expr = subs(dt_expr, q_t_vars, q_vars);
    % expr_f = subs(expr, new_vars, diff_vars);
    % dt_expr_f = diff(expr_f, t);
    % dt_expr = subs(dt_expr_f, diff_vars, new_vars);
end