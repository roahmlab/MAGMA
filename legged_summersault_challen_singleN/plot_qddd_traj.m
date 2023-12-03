function plot_qddd_traj(Xs, p, dp, U, bufull, t, tint)
% HF solution
q1s = Xs(1, :);
q1ds = Xs(2, :);


% integrated path using admissible control
q1 = p(1, :);
q1d = p(2, :);

% integrated path using admissible control
q1dds = diff(q1ds)./diff(t);

u = U(2, :);

bu = bufull(2, :);

%numerically differentiated jerk
qddd1s = diff(q1dds)./diff(t(2:end));

figure;
subplot(4,1,1)
plot(t,q1s,'r');
ylabel('$q_1$','Interpreter','latex')
legend('AGHF solution')

subplot(4,1,2)
plot(t,q1ds,'r');
ylabel('$qd_1$','Interpreter','latex')
legend('AGHF solution')

subplot(4,1,3)
plot(t(2:end),q1dds,'r');
ylabel('$qdd_1$','Interpreter','latex')
legend('AGHF solution')

subplot(4,1,4)
plot(t(3:end),qddd1s,'r');
ylabel('$qddd_1$','Interpreter','latex')
legend('AGHF solution', 'integrated path with unadmissible control')

figure
plot(t,u,'r');
ylabel('$u1$','Interpreter','latex')

end
