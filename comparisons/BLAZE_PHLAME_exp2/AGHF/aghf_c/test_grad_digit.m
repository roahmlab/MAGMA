% first symbolically
robot = createStandingFixedSpringDigit();
n = robot.NB;
m = length(robot.actNames);

% this position might be wrong since the 12 actuators of digit might not be in the right order
G = eye(2*n+m, 2*n+m);
G(1:2*n-m, 1:2*n-m) = G(1:2*n-m, 1:2*n-m) * lambda;

% setting up symbolic vectors
q_s = sym('q', [n, 1]);
qd_s = sym('qd', [n, 1]);
qdd_s = sym('qdd', [n, 1]);
x_s = [q_s; qd_s];
u_s = sym('u', [m, 1]);
ud_s = sym('ud', [m, 1]);
y_s = [x_s; u_s];
ydot = [qd_s; qdd_s; ud_s];

% get Inertia matrix, coriolis vector, B (mapps u to torques)
[H, C] = HandC(robot, q_s, qd_s);
% Zero out unactuated torques
% tau(robot.unactJoints) = 0;

%%
L = (ydot - F_d_sym).' * G * (ydot - F_d_sym);
jac_L = jacobian(L, y_s);