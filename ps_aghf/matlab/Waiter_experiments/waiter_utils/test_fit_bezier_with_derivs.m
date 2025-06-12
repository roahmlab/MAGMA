% Suppose you have time points and corresponding positions:
t = linspace(0, 2*pi, 100).';
q = sin(t);    % Some trajectory

% Fit a 5th-degree Bezier
degree = 7;
[P, evalBezier, evalAtT, evalderivAtT, evalsecondderivAtT] = fit_bezier2(t, q, degree, 1);

% Evaluate at some new time points
t_new = linspace(0, 2*pi, 200).';

pos = evalAtT(t_new);             % position
vel = evalderivAtT(t_new);        % velocity   (1st derivative w.r.t. t)
acc = evalsecondderivAtT(t_new);  % acceleration (2nd derivative w.r.t. t)

% Now you can plot or use pos, vel, acc in your application
figure;
subplot(3,1,1); plot(t_new, pos); title('Position (Bezier)');
subplot(3,1,2); plot(t_new, vel); title('Velocity (1st Derivative)');
subplot(3,1,3); plot(t_new, acc); title('Acceleration (2nd Derivative)');
