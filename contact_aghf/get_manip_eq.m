% Given a mechanical system consisting of point mass particles
% computes M(q), C(q, qd), G(q) from T, V

clear all;
clc;
close all;

%
syms m1 m2 m3 l1 l2 g t 'real'
syms q1_v q2_v q1d_v q2d_v q1dd_v q2dd_v

% The system is a double pendulum with a mass on the end of the second
% link. Each link has a point mass on the middle of the link.

rel_pos_m1 = 1/2;
rel_pos_m2 = 1/2;
% rel_pos_m1 = 1;
% rel_pos_m2 = 1;

p1 = (l1*rel_pos_m1) * [sin(q1_v); -cos(q1_v)];
p2 = (p1/rel_pos_m1) + (l2*rel_pos_m2) * [sin(q1_v + q2_v); -cos(q1_v + q2_v)];
p3 = (p1/rel_pos_m1) + (l2) * [sin(q1_v + q2_v); -cos(q1_v + q2_v)];

p1_dot = (l1*rel_pos_m1) * q1d_v * [cos(q1_v); sin(q1_v)];
p2_dot = (p1_dot / rel_pos_m1) + (l2*rel_pos_m2) * (q1d_v + q2d_v) * [cos(q1_v + q2_v); sin(q1_v + q2_v)];
p3_dot = (p1_dot /rel_pos_m1) + (l2) * (q1d_v + q2d_v) * [cos(q1_v + q2_v); sin(q1_v + q2_v)];

Tm1 = (1/2) * m1 * (p1_dot.' * p1_dot);
Tm2 = (1/2) * m2 * (p2_dot.' * p2_dot);
Tm3 = (1/2) * m3 * (p3_dot.' * p3_dot);
T = Tm1 + Tm2 + Tm3;
% T = Tm1 + Tm2;
T = simplify(T);

Vm1 = p1(2) * m1 * g;
Vm2 = p2(2) * m2 * g;
Vm3 = p3(2) * m3 * g;
V = Vm1 + Vm2 + Vm3;
% V = Vm1 + Vm2;
V = simplify(V);

%%

% Generalized coordinates and velocities
q = [q1_v; q2_v];
qd = [q1d_v; q2d_v];

% Mass matrix M(q) from kinetic energy
M = jacobian(jacobian(T, qd).', qd);
M = simplify(M);

% Gravity vector G(q) from potential energy
G = jacobian(V, q).';
G = simplify(G);

% Coriolis matrix C(q, qd) calculation
% https://underactuated.mit.edu/multibody.html
C = sym(zeros(2,2));
for k = 1:2
    for j = 1:2
        C(k, j) = 0;
        for i = 1:2
            % Christoffel symbols of the first kind
            C(k, j) = C(k, j) ...
                + (1/2) * (diff(M(k, j), q(i)) ...
                           + diff(M(k, i), q(j)) ...
                           - diff(M(i, j), q(k))) * qd(i);
        end
    end
end
C = simplify(C);

% Control matrix B (assume full actuation for this example)
B = eye(2);

%% Obtaining the jacobian of a frame positioned at frame 3
J_p3 = jacobian(p3, q);

% Initialize Jdot as a symbolic matrix of the same size as J
Jdot_p3 = sym(zeros(size(J_p3)));

% Compute the time derivative of each element of J
for i = 1:size(J_p3, 1)
    for j = 1:size(J_p3, 2)
        % Differentiate J_p3(i, j) with respect to time
        % Substitute dq/dt with qd for each term
        Jdot_p3(i, j) = diff(J_p3(i, j), q1_v) * q1d_v + diff(J_p3(i, j), q2_v) * q2d_v;
    end
end