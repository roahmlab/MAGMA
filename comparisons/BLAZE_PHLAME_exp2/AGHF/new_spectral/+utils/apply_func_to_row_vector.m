%% Move to common functions later
function [matrix] = apply_func_to_row_vector(func, values)
    % func is a function handle, returns a row vector
    % values: column vector
    temp_res = func(values(1));
    n_cols = length(temp_res);
    matrix = zeros(length(values), n_cols);
    for ii = 1 : length(values)
        matrix(ii, :) = func(values(ii));
    end
end
