function convertRobotToCppFile(robot, filename)
    % Export robot to a .txt file to load to C++
    % fields = ['numJoints', 'gravity', twist', 'inertia', 'Xtree', 'CoM', ...
    % 'transInertia', 'friction', 'damping', 'torque_limits', 'joint_limits', ...
    % 'gear_ratios']; 
    if nargin == 1
        error("File name is missing.")
    end
    [fid, errmsg]  = fopen(filename, 'w');
    if (fid < 0 ) 
        error(errmsg + ". Please check the path to file and/or filename.");
    elseif ~isstruct(robot)
        error("robot input is not a struct. Please check the input again.");
    end

    % fields exported 
    fields = []; 

    % Number of Joints
    if isfield(robot, 'NB')
        fprintf(fid, 'numJoints <%i>\n',robot.NB);
        fields = [fields, "numJoints"];
    end

    % gravity
    if isfield(robot, 'gravity')
        fprintf(fid, 'gravity <%0.30f %0.30f %0.30f>\n',robot.gravity(1), robot.gravity(2), robot.gravity(3));
        fields = [fields, "gravity"];
    end

    % Twist
    if isfield(robot, 'jtype')
        for i = 1:robot.NB
            [Xj, S] = jcalc(robot.jtype{i}, 0);
            fprintf(fid, 'twist %i <%i %i %i %i %i %i>\n', i-1, S);
        end
        fields = [fields, "twist"];
    end
    
    % Inertia
    if isfield(robot, 'I')
        for i = 1:robot.NB
            fprintf(fid, 'inertia %i <%0.30f %0.30f %0.30f %0.30f %0.30f %0.30f %0.30f %0.30f %0.30f %0.30f %0.30f %0.30f %0.30f %0.30f %0.30f %0.30f %0.30f %0.30f %0.30f>\n', ...
                i - 1, robot.I{i}(4, 4), robot.I{i}(1:3, 1:3)', robot.I{i}(1:3, 4:6)');
        end
        fields = [fields, "inertia"]; 
    end
    
    % Xtree
    if isfield(robot, "Xtree")
        for i = 1:robot.NB
            [R, p] = xToRp(robot.Xtree{i});
            fprintf(fid, 'Xtree %i <%0.30f %0.30f %0.30f %0.30f %0.30f %0.30f %0.30f %0.30f %0.30f %0.30f %0.30f %0.30f>\n', ...
                i - 1, R', p);
        end
        fields = [fields, "Xtree"];
    end
    
    % parent array
    if isfield(robot, "parent")
        fprintf(fid, "parent <");
        for i = 1:robot.NB
            fprintf(fid, "%i", robot.parent(i) - 1);
            if i ~= robot.NB
                fprintf(fid, " ");
            end
        end
        fprintf(fid, ">\n");
        fields = [fields, "parent"];
    end
    
    % CoM
    if isfield(robot, "I")
        for i = 1:robot.NB
            p_hat = robot.I{i}(1:3, 4:6) / robot.I{i}(4, 4);
            p = [p_hat(3, 2), p_hat(1, 3), p_hat(2, 1)];
            if robot.I{i}(4, 4) == 0
                p = zeros(3, 1);
            end
            fprintf(fid, "CoM %i <%0.15f %0.15f %0.15f>\n", i -1, p);
        end
        fields = [fields, "CoM"];
    end
    
    % Transmission inertia
    if isfield(robot, "transmissionInertia")
        fprintf(fid, "transI <");
        for i = 1:robot.NB
            fprintf(fid, "%0.17f", robot.transmissionInertia{i});
            if i ~= robot.NB
                fprintf(fid, " ");
            end
        end
        fprintf(fid, ">\n"); 
        fields = [fields, "transI"];
    end
    
    % Friction 
    if isfield(robot, 'friction')
        fprintf(fid, "friction <");
        for i = 1:robot.NB
            fprintf(fid, "%0.17f", robot.friction{i});
            if i ~= robot.NB
                fprintf(fid, " ");
            end
        end
        fprintf(fid, ">\n");
        fields = [fields, "friction"];
    end
    
    % Damping
    if isfield(robot, "damping") 
        fprintf(fid, "damping <");
        for i = 1:robot.NB
            fprintf(fid, "%0.17f", robot.damping{i});
            if i ~= robot.NB
                fprintf(fid, " ");
            end
        end
        fprintf(fid, ">\n");
        fields = [fields, "damping"];
    end

    if isfield(robot, "left_foot_X")
        fprintf(fid, "left_foot_X <");
        [R, p] = plux(robot.left_foot_X);
        for i = 1:3
            for j = 1:3
                fprintf(fid, "%0.17f", R(i, j));
                fprintf(fid, " ");
            end
        end
        for i = 1:3
            fprintf(fid, "%0.17f", p(i));
            if i ~= 3
                fprintf(fid, " ");
            end
        end
        fprintf(fid, ">\n");
        fields = [fields, "left_foot_X"];
    end
    
    if isfield(robot, "right_foot_X")
        fprintf(fid, "right_foot_X <");
        [R, p] = plux(robot.right_foot_X);
        for i = 1:3
            for j = 1:3
                fprintf(fid, "%0.17f", R(i, j));
                fprintf(fid, " ");
            end
        end
        for i = 1:3
            fprintf(fid, "%0.17f", p(i));
            if i ~= 3
                fprintf(fid, " ");
            end
        end
        fprintf(fid, ">\n");
        fields = [fields, "right_foot_X"];
    end

    if isfield(robot, "left_torso_X")
        fprintf(fid, "left_torso_X <");
        [R, p] = plux(robot.right_foot_X);
        for i = 1:3
            for j = 1:3
                fprintf(fid, "%0.17f", R(i, j));
                fprintf(fid, " ");
            end
        end
        for i = 1:3
            fprintf(fid, "%0.17f", p(i));
            if i ~= 3
                fprintf(fid, " ");
            end
        end
        fprintf(fid, ">\n");
        fields = [fields, "left_torso_X"];
    end

    if isfield(robot, "right_torso_X")
        fprintf(fid, "right_torso_X <");
        [R, p] = plux(robot.right_foot_X);
        for i = 1:3
            for j = 1:3
                fprintf(fid, "%0.17f", R(i, j));
                fprintf(fid, " ");
            end
        end
        for i = 1:3
            fprintf(fid, "%0.17f", p(i));
            if i ~= 3
                fprintf(fid, " ");
            end
        end
        fprintf(fid, ">\n");
        fields = [fields, "right_torso_X"];
    end
    fclose(fid);

    if isempty(fields)
        error("Robot model is empty. Please check robot model again.");
    end

end

%% 
function [R, p] = xToRp(x)
    p = x(4:6, 1:3);
    R = x(1:3, 1:3);
    p = -R'*p;
    p = [p(3, 2); -p(3, 1); p(2, 1)];
end
