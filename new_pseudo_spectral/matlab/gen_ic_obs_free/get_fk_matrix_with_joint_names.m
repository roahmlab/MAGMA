function [pos_fk_sto] = get_fk_matrix_with_joint_names( q_mat, robot, frame_names)
% q_mat(10, i) corresponds to frame_names(i)
% Input:
% -----
% robot: rigid body tree

joint_template = struct('JointName', 'a', 'JointPosition', 10);


[n_times, NB] = size( q_mat );
joint_config(NB) = joint_template;

assert(NB == length( frame_names ), "body_names does not have the same length as q(10, :)");
pos_fk_sto = zeros(n_times, NB, 3);

for ii = 1 : length( frame_names )
    frame_name = frame_names{ii};
    for jj = 1 : n_times
        % fprintf("ii: %d \t jj: %d \n", ii, jj);
        curr_q = q_mat(jj, :);
        

        % joint_config.JointName = frame_names;
        % joint_config.JointPosition = curr_q;
        for kk = 1 : NB
            joint_config(kk).JointName = frame_names{kk};
            joint_config(kk).JointPosition = curr_q(kk);
        end

        tform = getTransform(robot, joint_config, frame_name);
        pos_fk_sto(jj, ii, :) = tform2trvec(tform);
    end

end