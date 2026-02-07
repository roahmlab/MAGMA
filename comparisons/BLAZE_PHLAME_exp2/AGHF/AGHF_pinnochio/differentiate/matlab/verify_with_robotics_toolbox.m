clear; clc;

urdf_filename = 'kinova.urdf';

model = create_model_from_urdf(urdf_filename);
% model = create_model_from_urdf('three-link_3JDOF_tail_robot_drd.urdf', 'Rx', true);
model = rmfield(model, 'friction');
model = rmfield(model, 'damping');
model = rmfield(model, 'transmissionInertia');

robot = importrobot(urdf_filename);
robot.DataFormat = 'row';
robot.Gravity = model.gravity';

q = randomConfiguration(robot)';
qd = rand(model.NB, 1);
qdd = rand(model.NB, 1);
tau = rand(model.NB, 1);

H_matlab = massMatrix(robot, q');
[H_spatial, C] = HandC(model, q, qd);

disp('inertia matrix difference:');
disp(H_matlab - H_spatial);

tau_matlab = inverseDynamics(robot, q', qd', qdd');
tau_spatial = ID(model, q, qd, qdd);

disp('inverse dynamics difference:');
disp(tau_matlab' - tau_spatial);

qdd_matlab = forwardDynamics(robot, q', qd', tau');
qdd_spatial = FDab(model, q, qd, tau);

disp('forward dynamics difference:');
disp(qdd_matlab' - qdd_spatial);