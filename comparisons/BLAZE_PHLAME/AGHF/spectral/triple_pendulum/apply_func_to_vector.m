%% Move to common functions later
function [matrix] = apply_func_to_vector(func, values)
    % func is a function handle
    % values: column vector
    temp_res = func(values(1));
    n_cols = length(temp_res);
    matrix = zeros(length(values), n_cols);
    for ii = 1 : length(values)
        matrix(ii, :) = func(values(ii));
    end
end
