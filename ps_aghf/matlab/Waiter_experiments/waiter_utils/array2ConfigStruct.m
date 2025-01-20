function configStruct = array2ConfigStruct(robot, jointConfig)
    % Converts a numerical joint configuration array to a struct array.
    %
    % Inputs:
    %   robot        - A rigidBodyTree object representing the robot model.
    %   jointConfig  - 1xN numerical array of joint positions.
    %
    % Output:
    %   configStruct - Struct array with fields 'JointName' and 'JointPosition'.
    
    % Get joint names from the robot model
    % Extract joint names from non-fixed joints only
    jointNames = cell(1, numel(robot.Bodies));
    count = 0;
    for i = 1:numel(robot.Bodies)
        joint = robot.Bodies{i}.Joint;
        if ~strcmp(joint.Type, 'fixed') % Ignore fixed joints
            count = count + 1;
            jointNames{count} = joint.Name;
        end
    end
    
    % Trim unused cells if any fixed joints were present
    jointNames = jointNames(1:count);
    
    % Validate jointConfig length matches jointNames
    if numel(jointConfig) ~= count
        error('The number of joint positions does not match the number of non-fixed joints.');
    end
    
    % Map joint positions to joint names
    configStruct = struct('JointName', jointNames, 'JointPosition', num2cell(jointConfig));
end