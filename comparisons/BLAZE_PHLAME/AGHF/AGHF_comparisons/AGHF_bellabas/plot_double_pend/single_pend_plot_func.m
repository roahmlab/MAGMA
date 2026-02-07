function single_pend_plot_func(t,tint,Xs,Xint,Xf,U,bufull,L,plot_title,sgrids)

%

% HF solution
q1s = Xs(1, :);
q1ds = Xs(2, :);


% integrated path using admissible control
q1 = Xint(1, :);
q1d = Xint(2, :);


% integrated path using full control
q1f = Xf(1, :);
q1df = Xf(2, :);

u1 = U(1, :);
u2 = U(2, :);

bu1 = bufull(1, :);
bu2 = bufull(2, :);


figure;
% plot(t,q1s,'r', t,q1f,'*g', t,q1,'b');
plot(t,q1s,'r', t,q1f,'*g');
ylabel('$q_1$','Interpreter','latex')
legend('AGHF solution','integrated path')
% legend('AGHF solution','integrated path', 'integrated path with unadmissible control')


% sgtitle('Using code from the summersault paper');
title(plot_title)
% subplot(2, 2, 3)
% % plot(t,q1ds,'r', t,q1df,'*g', t,q1d,'b');
% plot(t,q1ds,'r', t,q1df,'*g');
% ylabel('$\dot{q}_1$','Interpreter','latex')
% 
% subplot(2, 2, 4)
% % plot(t,q2ds,'r', t,q2df,'*g', t,q2d,'b');
% plot(t,q2ds,'r', t,q2df,'*g');
% ylabel('$\dot{q}_2$','Interpreter','latex')


figure;
subplot(2,2,2)
plot(t,u1,tint,bu1);
legend('u1', 'bu1');
hold on
subplot(2,2,4)
plot(t,u2,tint,bu2);
hold on

subplot(2,2,1)
plot(t,q1s,'r', t,q1f,'*g', t,q1,'b');
ylabel('$q_1$','Interpreter','latex')
legend('AGHF solution','integrated path', 'integrated path with unadmissible control')

subplot(2,2,3)
plot(t,q1ds,'r', t,q1df,'*g', t,q1d,'b');
ylabel('$q_1d$','Interpreter','latex')

% figure;
% plot(sgrids,L)
% ylabel('L','Interpreter','latex')
% title(plot_title)






