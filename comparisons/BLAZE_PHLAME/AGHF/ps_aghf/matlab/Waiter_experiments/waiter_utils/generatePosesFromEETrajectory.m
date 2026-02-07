function poses = generatePosesFromEETrajectory(robot, trajectory, ikSolver, initialGuess_traj, rotation)
    % Generates robot poses for tracking a given end-effector trajectory.
    %
    % Inputs:
    %   robot        - A rigidBodyTree object representing the robot model.
    %   trajectory   - numPoints x 3 matrix of end-effector [x, y, z] trajectory points.
    %   ikSolver     - An inverseKinematics object for solving inverse kinematics.
    %   initialGuess - A guess to pass into the IK solver
    %   rotation     - A struct with axis and theta for EE rotation wrt world frame
    %
    % Output:
    %   poses      - numPoints x N matrix of joint configurations (N: number of joints).
    
    % Validate inputs
    if size(trajectory, 2) ~= 3
        error('Trajectory must be an numPoints x 3 matrix of [x, y, z] points.');
    end

    if nargin < 4
        initialGuess_traj = [];
        rotation = [];
    elseif nargin < 5
        rotation = [];
    end
    
    % Extract the end-effector name from the robot
    endEffectorName = robot.BodyNames{end};
    
    % Define initial guess for joint configurations
    if isempty(initialGuess_traj)
        initialGuess_traj = homeConfiguration(robot);
    end
    
    % Define weights for the inverse kinematics solver
    weights = [1, 1, 1, 1, 1, 1]; % Full weight for position and orientation
    
    % if initialGuess is a single struct then assume that it is a single
    % initial guess for the initial pose and set update_flag accordingly.
    % If its not assume its a trajectory on initial guesses for each traj
    % point
    % update_flag = 0 -- update based on previous IK solution
    % update_flag = 1 -- update based on next entry in initialGuess
    if isstruct(initialGuess_traj)
        % Allocate space for poses
        numPoints = size(trajectory, 1);
        N = numel(initialGuess_traj);
        poses = zeros(numPoints, N);
        initialGuess = initialGuess_traj;
        update_flag = 0;
    elseif size(initialGuess_traj,1) == size(trajectory,1)
        numPoints = size(trajectory, 1);
        N = size(initialGuess_traj,2);
        poses = zeros(numPoints, N);
        initialGuess = array2ConfigStruct(robot, initialGuess_traj(1,:));
        update_flag = 1;
    else
        warning('Invalid initialGuess structure')
    end

    
    % Solve inverse kinematics for each trajectory point
    for i = 1:numPoints
        % if rotation is non empty and a struct take in axis and theta, however if its non empty but a
        % matrix assume its a collection of quaternions
        if ~isempty(rotation) && isstruct(rotation)
            % Create a desired end-effector pose accounting for rotation
            rotMatrix = axang2rotm([rotation.axis, rotation.theta(i)]); % Convert axis-angle to rotation matrix
            tform = eye(4); % Initialize as identity matrix
            tform(1:3, 1:3) = rotMatrix; % Assign rotation  
            tform(1:3, 4) = trajectory(i, :).'; % Assign translation
        elseif ~isempty(rotation) && size(rotation,2) == 4
            rotMatrix = quat2rotm(rotation(i,:));
            tform = eye(4); % Initialize as identity matrix
            tform(1:3, 1:3) = rotMatrix; % Assign rotation  
            tform(1:3, 4) = trajectory(i, :).'; % Assign translation
        else
            % Create a desired end-effector pose without rotation
            tform = trvec2tform(trajectory(i, :)); % Convert [x, y, z] to a homogeneous transform
            tform(1,1) = -tform(1,1);
            tform(2,2) = -tform(2,2);
        end
        % Solve IK
        [configSol, solInfo] = ikSolver(endEffectorName, tform, weights, initialGuess);
        
        % Store the joint configuration
        poses(i, :) = [configSol.JointPosition];
        
        % Update the initial guess for the next iteration
        if update_flag && (i < numPoints)
            initialGuess = array2ConfigStruct(robot, initialGuess_traj(i+1,:));
        else
            initialGuess = configSol;
        end
    end
end
