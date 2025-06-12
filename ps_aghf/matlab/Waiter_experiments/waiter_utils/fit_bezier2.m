function [P, evalBezier, evalAtT, varargout] = fit_bezier(t, q, degree, plot_on)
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

    % ---- Create derivative & second-derivative function handles ----
    evalderivAtT = @(t_eval) evaluateBezierDerivativeTime(P, t_eval, t_min, t_max);
    evalsecondderivAtT = @(t_eval) evaluateBezierSecondDerivativeTime(P, t_eval, t_min, t_max);    

    varargout{1} = evalderivAtT;
    varargout{2} = evalsecondderivAtT;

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

% -------------------------------------------------------------------------
% Subfunction: Evaluate a Bezier polynomial at parameter u
function val = evaluateBezier(P, u)
    % P: Control points [P_0; P_1; ...; P_n]
    % u: Scalar or vector in [0,1]

    u = u(:);
    n = length(P) - 1;
    val = zeros(size(u));
    for k = 0:n
        val = val + P(k+1)*nchoosek(n, k)*(1-u).^(n-k).*u.^k;
    end
end

% -------------------------------------------------------------------------
% Subfunction: Evaluate the first derivative wrt time
function val = evaluateBezierDerivativeTime(P, t_eval, t_min, t_max)
    % We first compute derivative wrt u, then multiply by du/dt.
    % du/dt = 1 / (t_max - t_min).

    % Convert t_eval -> u_eval
    u_eval = (t_eval - t_min) / (t_max - t_min);

    % Evaluate derivative wrt u
    dBdu = evaluateBezierDerivativeWrtU(P, u_eval);

    % Now apply the chain rule for d/dt
    val = (1 / (t_max - t_min)) * dBdu;
end

% -------------------------------------------------------------------------
% Subfunction: Evaluate the second derivative wrt time
function val = evaluateBezierSecondDerivativeTime(P, t_eval, t_min, t_max)
    % B''(t) = B''(u) * (du/dt)^2 
    % where du/dt = 1/(t_max - t_min).

    u_eval = (t_eval - t_min) / (t_max - t_min);

    % Evaluate second derivative wrt u
    d2Bdu2 = evaluateBezierSecondDerivativeWrtU(P, u_eval);

    % Apply chain rule factor [du/dt]^2
    val = (1 / (t_max - t_min))^2 * d2Bdu2;
end

% -------------------------------------------------------------------------
% Subfunction: Evaluate the first derivative wrt u for a Bezier curve
function dBdu = evaluateBezierDerivativeWrtU(P, u)
    % If B(u) is degree n, B'(u) is an (n-1)-degree Bezier with control 
    % points D_k = n * (P_{k+1} - P_k).

    n  = length(P) - 1;
    if n < 1
        dBdu = zeros(size(u));
        return;
    end

    % Build derivative control points
    D = zeros(n,1);
    for k = 1:n
        D(k) = n * (P(k+1) - P(k));
    end
    
    % Evaluate this (n-1)-degree Bezier polynomial at u
    dBdu = evaluateBezier(D, u);
end

% -------------------------------------------------------------------------
% Subfunction: Evaluate the second derivative wrt u for a Bezier curve
function d2Bdu2 = evaluateBezierSecondDerivativeWrtU(P, u)
    % For B(u) of degree n, B''(u) is an (n-2)-degree Bezier with 
    % control points D2_k = n*(n-1)*(P_{k+2} - 2P_{k+1} + P_k).

    n  = length(P) - 1;
    if n < 2
        d2Bdu2 = zeros(size(u));
        return;
    end

    % Build second-derivative control points
    D2 = zeros(n-1,1);
    for k = 1:(n-1)
        D2(k) = n*(n-1)*( P(k+2) - 2*P(k+1) + P(k) );
    end

    % Evaluate this (n-2)-degree Bezier polynomial at u
    d2Bdu2 = evaluateBezier(D2, u);
end
