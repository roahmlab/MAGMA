function [H2, joint_map] = reorder_inertia_matrix(robot1, robot2, H1)
% robot1 and robot2 are the same robot, but have different joint orders
% reorder the inertia matrix of robot1 according to the order of robot2

assert(robot1.NB == robot2.NB);

% change all '-' notion to '_' (for Digit specfically)
for i = 1:robot1.NB
    robot1.jointNames(i) = strrep(robot1.jointNames(i), '-', '_');
    robot2.jointNames(i) = strrep(robot2.jointNames(i), '-', '_');
end

% build the map between the joints
joint_map = zeros(1, robot1.NB);
for i = 1:robot1.NB
    robot2_joint_id = find(robot2.jointNames == robot1.jointNames(i));

    if isempty(robot2_joint_id)
        error('can not find joint %d in robot2!', i);
    else
        joint_map(robot2_joint_id) = i;
    end
end

H2 = zeros(size(H1));

% reorder the inertia matrix
for i = 1:robot1.NB
    for j = 1:i
        H2(i, j) = H1(joint_map(i), joint_map(j));
        H2(j, i) = H2(i, j);
    end
end

