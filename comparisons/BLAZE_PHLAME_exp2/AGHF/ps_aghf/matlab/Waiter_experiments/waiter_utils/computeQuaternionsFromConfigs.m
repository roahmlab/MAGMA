function quaternions = computeQuaternionsFromConfigs(robot, jointConfigs, startFrame, endFrame)
    % Computes the quaternion representation of the end-effector rotation
    % for a set of joint configurations.
    %
    % Inputs:
    %   robot          - A rigidBodyTree object representing the robot model.
    %   jointConfigs   - numConfigs x 7 matrix of joint configurations (numConfigs configurations, 7 joints each).
    %   endEffectorName - Name of the end-effector link (string).
    %
    % Output:
    %   quaternions    - numConfigs x 4 matrix of quaternions [w, x, y, z] for each configuration.
    
    % Validate the input dimensions
    [numConfigs, numJoints] = size(jointConfigs);

    % Preallocate space for quaternions
    quaternions = zeros(numConfigs, 4);
    
    % Loop through each configuration
    for i = 1:numConfigs
        % Extract the i-th joint configuration as a struct
        jointConfigStruct = array2ConfigStruct(robot, jointConfigs(i, :));
        
        % Compute the transformation matrix for the end effector
        tform = getTransform(robot, jointConfigStruct, endFrame, startFrame);
        
        % Extract the rotation matrix
        rotMatrix = tform(1:3, 1:3);
        
        % Convert the rotation matrix to a quaternion
        quaternions(i, :) = rotm2quat(rotMatrix);
    end
end