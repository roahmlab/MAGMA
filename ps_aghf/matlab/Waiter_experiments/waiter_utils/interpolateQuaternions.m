function interpolatedQuaternions = interpolateQuaternions(quaternions, nPoints)
    % Interpolates a set of quaternions to generate more points using quatinterp.
    %
    % Inputs:
    %   quaternions  - 5x4 array of quaternions [w, x, y, z].
    %   nPoints      - Total number of interpolated points (e.g., 100).
    %
    % Output:
    %   interpolatedQuaternions - nPoints x 4 array of interpolated quaternions.

    % Validate inputs
    if size(quaternions, 2) ~= 4
        error('Input quaternions must be a Nx4 array.');
    end

    % Number of input quaternions
    nQuats = size(quaternions, 1);

    % Define original and target interpolation indices
    originalIndices = linspace(0, 1, nQuats);
    targetIndices = linspace(0, 1, nPoints);

    % Initialize output
    interpolatedQuaternions = zeros(nPoints, 4);

    % Perform interpolation between each consecutive pair of quaternions
    for i = 1:nQuats - 1
        % Interpolate between quaternions[i] and quaternions[i + 1]
        numSegmentPoints = sum(targetIndices >= originalIndices(i) & targetIndices <= originalIndices(i + 1));
        segmentFractions = linspace(0, 1, numSegmentPoints);

            
        quat_i = repmat(quatnormalize(quaternions(i, :)), [numSegmentPoints,1] );
        quat_ip1 = repmat(quatnormalize(quaternions(i+1, :)), [numSegmentPoints,1] );
        % Use quatinterp to interpolate for this segment
        interpolatedSegment = quatinterp(quat_i, quat_ip1, segmentFractions, 'slerp');
        
        % Append to the result
        startIdx = find(targetIndices >= originalIndices(i), 1, 'first');
        interpolatedQuaternions(startIdx:startIdx + numSegmentPoints - 1, :) = interpolatedSegment;
    end

end
