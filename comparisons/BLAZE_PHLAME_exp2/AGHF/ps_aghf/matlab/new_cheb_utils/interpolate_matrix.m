function interpolated_values = interpolate_matrix(matrix, times, query_times)
    % interpolate_matrix Interpolates a matrix of values over time.
    %
    % Args:
    %   matrix (double matrix): Matrix of values with dimensions (N_times, N_dimension).
    %   times (double vector): Time vector corresponding to the rows of the matrix.
    %   query_times (double vector): Times at which interpolation is required.
    %
    % Returns:
    %   interpolated_values (double matrix): Interpolated values at the specified 
    %                                        query times with dimensions 
    %                                        (length(query_times), N_dimension).

    [n_rows, n_cols] = size(matrix);

    % Check if dimensions are compatible
    if length(times) ~= n_rows
        error('The number of rows in the matrix must be equal to the length of the times vector.');
    end

    % Check if times is monotonically increasing
    if any(diff(times) <= 0)
        error('`times` HAS to be monotonically increasing.');
    end

    % Initialize output
    interpolated_values = zeros(length(query_times), n_cols);

    % Interpolate each dimension
    for i = 1:n_cols
        % Using linear interpolation with extrapolation
        interpolated_values(:, i) = interp1(times, matrix(:, i), query_times, 'linear', 'extrap');
    end
end
