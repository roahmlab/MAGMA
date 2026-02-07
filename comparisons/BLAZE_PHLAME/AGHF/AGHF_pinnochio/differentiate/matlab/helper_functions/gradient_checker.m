function max_differences = gradientChecker(functionHandle, gradientHandle, numOutputDim, rangeLower, rangeUpper, numTests, stepLength)
% check gradient in a more rigorous way
fprintf('Start gradient checker!\n');

numDim = length(rangeLower);

assert(numDim == length(rangeUpper));

if isempty(gradientHandle)
    evaluateTogether = true;
else
    evaluateTogether = false;
end

if nargin < 6
    numTests = 1000;
end

if nargin < 7
    stepLength = 1e-7;
end

max_differences = zeros(numOutputDim, numDim);

for i = 1:numTests
    x = (rangeUpper- rangeLower) .* rand(numDim, 1) + rangeLower;

    if evaluateTogether
        [~, df] = functionHandle(x);
    else
%         f = functionHandle(x);
        df = gradientHandle(x);
    end

    df_numerical = zeros(numOutputDim, numDim);

    for j = 1:numDim
        x_forward = x;
        x_forward(j) = x(j) + stepLength;

        x_backward = x;
        x_backward(j) = x(j) - stepLength;

        f_forward = functionHandle(x_forward);
        f_backward = functionHandle(x_backward);

        df_numerical(:, j) = (f_forward - f_backward) / (2 * stepLength);
    end

    max_differences = max(max_differences, abs(df_numerical - df));

    if mod(i, numTests / 10) == 0
        fprintf('    Finished %.2f%%, max difference: %e\n', floor(i / numTests * 10) * 10, max(max(abs(max_differences))));
    end
end

end

