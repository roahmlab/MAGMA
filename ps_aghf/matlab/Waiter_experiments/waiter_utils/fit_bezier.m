function [P, evalBezier, evalAtT] = fit_bezier(t, q, degree, plot_on)
% fit_bezier Fit a Bezier polynomial of given degree to trajectory data (t, q).
%
%   Inputs:
%       t       - Vector of parameter values (e.g., time). Size: Nx1
%       q       - Vector of trajectory values corresponding to t. Size: Nx1
%       degree  - Scalar integer specifying the Bezier polynomial degree.
%       plot_on    - binary value stating whether to plot fit or not
%
%   Outputs:
%       P         - Control points (P_0, P_1, ..., P_n) for the fitted Bezier curve. Size: (degree+1)x1
%       evalBezier - A function handle f(u) that evaluates the fitted Bezier polynomial at normalized parameter u in [0,1].
%       evalAtT    - A function handle f(t_eval) that evaluates the fitted Bezier polynomial at original parameter t_eval.
    

    if nargin < 4
        plot_on = 0;
    end
    t = t(:);
    q = q(:);

    % Normalize parameter t to [0, 1]
    t_min = min(t);
    t_max = max(t);
    u = (t - t_min) / (t_max - t_min);

    n = degree;
    N = length(t);

    % Construct the matrix M where M(i, k) = nCk*(1-u(i))^(n-k)*u(i)^k
    M = zeros(N, n+1);
    for i = 1:N
        for k = 0:n
            M(i, k+1) = nchoosek(n, k) * (1 - u(i))^(n-k) * u(i)^k;
        end
    end

    % Solve the least-squares problem: M * P = q
    P = M \ q;

    % Create a function handle to evaluate the Bezier polynomial at normalized u
    evalBezier = @(u_eval) evaluateBezier(P, u_eval);

    % Create a function handle to evaluate at original t values
    evalAtT = @(t_eval) evalBezier((t_eval - t_min) / (t_max - t_min));

    if plot_on
        % Evaluate the fitted curve at the original points
        q_fitted = evalAtT(t);
        
        % Plot original data and fitted curve
        figure;
        plot(t, q, 'o', t, q_fitted, '-');
        legend('Original Data', 'Bezier Fit');
        xlabel('t'); ylabel('q');
        title('Bezier Curve Fitting');

    end

end

function val = evaluateBezier(P, u)
% evaluateBezier Evaluate a Bezier polynomial defined by control points P at parameter u.
% P: Control points vector of length n+1
% u: Scalar or vector in [0,1]

    u = u(:);
    n = length(P)-1;
    val = zeros(size(u));
    for k = 0:n
        val = val + P(k+1)*nchoosek(n, k)*((1-u).^(n-k)).*(u.^k);
    end
end
