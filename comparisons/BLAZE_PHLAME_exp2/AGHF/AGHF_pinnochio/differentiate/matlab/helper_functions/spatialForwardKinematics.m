function [R, p, dR, dp, ddR, ddp] = spatialForwardKinematics(robot, q, jointInd, frameInd, endX, baseX, compactForm, spatialForm)
% Calculate forward kinematics to the joint ind times the
% optional end effector transform, expressed in frameInd
% Inputs: 
%       robot: a robot instance containing the definition of a kinematics three
%       q: a coordinate vector whose dimension is robot.NB
%       jointInd: an integer representing the end joint index or a string representing the end joint name
%       frameInd: an integer representing the begin joint index or a string representing the begin joint name
%       endX: a 6x6 matrix that represents the spatial transformation matrix of the end effector
%       baseX: a 6x6 matrix that represents the spatial transformation matrix from the beginning to frameInd joint
% Outputs:
%       R: the 3x3 rotation matrix of the jointInd joint frame
%       p: the 3x1 translation vector of the jointInd joint frame
%       dR: the jacobian of the rotation matrix w.r.t all joints
%       dp: the jacobian of the translation vector w.r.t all joints
%       ddR: the hessian of the rotation matrix w.r.t all joints
%       ddp: the hessian of the translation vector w.r.t all joints
% Options:
%       compactForm: turn R into a 9x1 vector instead of 3x3 matrix
%                    turn dR into a 9xNB matrix
%                    turn ddR into a 9 {NB*NB matrix} cell
%                    to make jacobian and hessian easier to be multiplied with other vectors 
%       spatialForm: return a spatial transformation matrix instead of rotation and translation
%                    there will only be three output then: X, dX, ddX
%                    R will be the spatial transformation matrix of the jointInd joint frame (X)   
%                    p will be the jacobian of the spatial transformation matrix of the jointInd joint frame (dX)
%                    dp will be the hessian of the spatial transformation matrix of the jointInd joint frame (ddX)
%                    dp, ddR, ddp are not defined
%
% same for p
% 
% option spatialForm: return the original 6x6 spatial transformation matrix
% 

    %% Handle input
    if nargin < 5 
        endX = eye(6);
    elseif endX == -1 %Use appearance data
        assert(isequal(robot.appearance.body{jointInd}{1}, 'cyl'), sprintf("Attempted " + ...
            "to generate endX from appearance data for joint %d but " + ...
            "robot.appearance.body{%d}{1} is not a cylinder", jointInd, jointInd));
        if (length(robot.appearance.body{1}) ~= 3)
            warning("robot.appearance.body{%d} seems to contain multiple " + ...
                "drawing instructions. Only the first will be used.", jointInd);
        end
        endX = plux(eye(3), robot.appearance.body{jointInd}{2}(2, :)'); %Endpoint of cylinder
    elseif size(endX,1) == 4 && size(endX,2) == 4
        endX = plux(endX(1:3,1:3)', endX(1:3,4));
    end

    if nargin < 7
        compactForm = false;
    end

    if nargin < 8
        spatialForm = false;
    end

    if (spatialForm && nargout > 1) || ...
       (~spatialForm && nargout > 2)
        ifJacobian = true;
    else
        ifJacobian = false;
    end

    if (spatialForm && nargout > 2) || ...
       (~spatialForm && nargout > 4)
        ifHessian = true;
    else
        ifHessian = false;
    end

    if ischar(jointInd) || isstring(jointInd)
        for i = 1:robot.NB
            if strcmp(robot.jointNames{i}, jointInd)
                jointInd = i;
                break;
            end
        end

        if ischar(jointInd)
            error('joint does not exist!');
        end
    end

    if ischar(frameInd) || isstring(frameInd)
        for i = 1:robot.NB
            if strcmp(robot.jointNames{i}, frameInd)
                frameInd = i;
                break;
            end
        end

        if ischar(frameInd)
            error('joint does not exist!');
        end
    end

    if nargin < 4
        frameInd = 0;
    end

    %% Initialization
    i = jointInd;
    ind = [];
    while i ~= frameInd
        ind = [i, ind];
        i = robot.parent(i);
    end
    
    if nargin < 6
        baseX = eye(6);
    elseif size(baseX,1) == 4 && size(baseX,2) == 4
        baseX = plux(baseX(1:3,1:3)', baseX(1:3,4));
    elseif isempty(baseX)
        baseX = eye(6);
    end
    X = baseX;

    if ifJacobian
        dXdq = cell(1,robot.NB);
        for i = ind
            dXdq{i} = eye(6);
        end
    end

    if ifHessian
        ddXddq = cell(robot.NB,robot.NB);
        for i = ind
            for k = ind
                ddXddq{i,k} = eye(6);
            end
        end
    end
    
    %% Compute forward kinematics
    % Xtree is the coordinate transform from parent to the child
    for i = ind
        [Xj,dXjdq,ddXjddq,~] = d_jcalc( robot.jtype{i}, q(i) );

        if ifJacobian
            for k = ind
                if k == i
                    dXdq{k} = (  dXjdq * robot.Xtree{i}  ) * dXdq{k};
                else
                    dXdq{k} = (  Xj * robot.Xtree{i}  ) * dXdq{k};
                end

                % perform simplication
                % default simplication threshold: 1e-10
                if isa(X, 'sym') 
                    if isfield(robot, 'name') && (strcmp(robot.name, 'StandingDigit') || strcmp(robot.name, 'StandingFixedSpringDigit'))
                        dXdq{k} = constraintsSimplification(dXdq{k}, q(4:end), q(1:3));
                    else
                        dXdq{k} = constraintsSimplification(dXdq{k}, q);
                    end
                end
            end
        end

        if ifHessian
            for k = ind
                for r = ind
                    if r >= k
                        if k == i && r == i
                            ddXddq{k,r} = ( ddXjddq * robot.Xtree{i} ) * ddXddq{k,r};
                        elseif k == i || r == i
                            ddXddq{k,r} = ( dXjdq * robot.Xtree{i} ) * ddXddq{k,r};
                        else
                            ddXddq{k,r} = ( Xj * robot.Xtree{i} ) * ddXddq{k,r};
                        end

                        % perform simplication
                        % default simplication threshold: 1e-10
                        if isa(X, 'sym') 
                            if isfield(robot, 'name') && (strcmp(robot.name, 'StandingDigit') || strcmp(robot.name, 'StandingFixedSpringDigit'))
                                % check if this condition is required or is
                                % a product of my fake "c" used in testing
                                if isa(ddXddq{k,r}, 'sym')
                                    ddXddq{k,r} = constraintsSimplification(ddXddq{k,r}, q(4:end), q(1:3));
                                else
                                    ddXddq{k,r} = ddXddq{r,k};
                                end
                            else
                                ddXddq{k,r} = constraintsSimplification(ddXddq{k,r}, q);
                            end
                        end
                    else
                        ddXddq{k,r} = ddXddq{r,k};
                    end
                end
            end
        end

        X = (  Xj * robot.Xtree{i}  ) * X;

        % perform simplication
        % default simplication threshold: 1e-10
        if isa(X, 'sym') 
            if isfield(robot, 'name') && (strcmp(robot.name, 'StandingDigit') || strcmp(robot.name, 'StandingFixedSpringDigit'))
                X = constraintsSimplification(X, q(4:end), q(1:3));
            else
                X = constraintsSimplification(X, q);
            end
        end
    end

    X = endX * X;

    if ifJacobian
        for k = ind
            dXdq{k} = endX * dXdq{k} * baseX;
        end
    end

    if ifHessian
        for k = ind
            for r = ind
                ddXddq{k,r} = endX * ddXddq{k,r} * baseX;
            end
        end
    end
    
    % Plux gives the translation vector (-R*p), which is A's origin in B's
    % frame. The FK is calculated backward, we need to invert the
    % transformation. Since Plux gives the translation vector (-R*p), which
    % is A's origin in B's frame, we do not need to invert the translation
    % vector and only invert the rotational matrix, R. 
    if ~spatialForm
        [R, p] = plux(X);
    end

    %% Handle output
    if spatialForm
        R = X;

        if ifJacobian
            p = dXdq;
        end

        if ifHessian
            dR = ddXddq;
        end
    else
        if compactForm
            R = reshape(R, [9,1]);
        else
            R = R';
        end

        if ifJacobian
            if isa(q, 'sym')
                dp = sym(zeros(3,robot.NB));
            else
                dp = zeros(3,robot.NB);
            end
    
            if ~compactForm
                dR = cell(robot.NB,1);
                for k = ind
                    [dR{k}, dp(:,k)] = d_plux( X, dXdq{k} );
                    dR{k} = dR{k}';
                end
            else
                if isa(q, 'sym')
                    dR = sym(zeros(9,robot.NB));
                else
                    dR = zeros(9,robot.NB);
                end

                for k = ind
                    [temp, dp(:,k)] = d_plux( X, dXdq{k} );
                    dR(:,k) = reshape(temp, [9,1]);
                end
            end
        end
    
        if ifHessian
            if ~compactForm
                ddR = cell(robot.NB,robot.NB);
                ddp = cell(robot.NB,robot.NB);
            else
                ddR = cell(9,1);
                for i = 1:9
                    ddR{i} = zeros(robot.NB,robot.NB);
                end
    
                ddp = cell(3,1);
                for i = 1:3
                    ddp{i} = zeros(robot.NB,robot.NB);
                end
            end
    
            if ~compactForm
                for k = ind
                    for r = ind
                        if r >= k % The rotation part (ddRddx) is okay but the translation part (ddpddx) is not aligned between matlab and cpp for off-diagonal parts from ddXddq.  
                            [ddR{k,r}, ddp{k,r}] = dd_plux( X, dXdq{k}, dXdq{r}, ddXddq{k,r} );
                            ddR{k,r} = ddR{k,r}';
                        else
                            ddR{k,r} = ddR{r,k};
                            ddp{k,r} = ddp{r,k};
                        end
                    end
                end
            else
                for k = ind
                    for r = ind
                        if r >= k
                            [temp1, temp2] = dd_plux( X, dXdq{k}, dXdq{r}, ddXddq{k,r} );
                            temp1 = reshape(temp1, [9,1]);
                            for i = 1:9
                                ddR{i}(k,r) = temp1(i);
                            end
                            for i = 1:3
                                ddp{i}(k,r) = temp2(i);
                            end
                        else
                            for i = 1:9
                                ddR{i}(k,r) = ddR{i}(r,k);
                            end
                            for i = 1:3
                                ddp{i}(k,r) = ddp{i}(r,k);
                            end
                        end                     
                    end
                end
            end
        end
    end 
end