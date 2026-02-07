function double_pend_plot_func(t,tint,Xs,Xint,Xf,U,bufull,L,plot_title,sgrids)

%

% HF solution
q1s = Xs(1, :);
q2s = Xs(2, :);
q1ds = Xs(3, :);
q2ds = Xs(4, :);

% integrated path using admissible control
q1 = Xint(1, :);
q2 = Xint(2, :);
q1d = Xint(3, :);
q2d = Xint(4, :);

% integrated path using full control
q1f = Xf(1, :);
q2f = Xf(2, :);
q1df = Xf(3, :);
q2df = Xf(4, :);

u1 = U(1, :);
u2 = U(2, :);
u3 = U(3, :);
u4 = U(4, :);

bu1 = bufull(1, :);
bu2 = bufull(2, :);
bu3 = bufull(3, :);
bu4 = bufull(4, :);

figure;
subplot(2, 1, 1)
% plot(t,q1s,'r', t,q1f,'*g', t,q1,'b');
plot(t,q1s,'r', t,q1f,'*g');
ylabel('$q_1$','Interpreter','latex')
legend('AGHF solution','integrated path')
% legend('AGHF solution','integrated path', 'integrated path with unadmissible control')

subplot(2, 1, 2)
% plot(t,q2s,'r', t,q2f,'*g', t,q2,'b');
plot(t,q2s,'r', t,q2f,'*g');
ylabel('$q_2$','Interpreter','latex')

% sgtitle('Using code from the summersault paper');
sgtitle(plot_title)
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
subplot(6,2,2)
plot(t,u1,tint,bu1);
legend('u1', 'bu1');
hold on
subplot(6,2,4)
plot(t,u2,tint,bu2);
hold on
subplot(6,2,6)
plot(t,u3,tint,bu3);
hold on
subplot(6,2,8)
plot(t,u4,tint,bu4);
hold on

subplot(6,2,1)
plot(t,q1s,'r', t,q1f,'*g', t,q1,'b');
ylabel('$q_1$','Interpreter','latex')
legend('AGHF solution','integrated path', 'integrated path with unadmissible control')

subplot(6,2,3)
plot(t,q2s,'r', t,q2f,'*g', t,q2,'b');
ylabel('$q_2$','Interpreter','latex')

subplot(6,2,5)
plot(t,q1ds,'r', t,q1df,'*g', t,q1d,'b');
ylabel('$q_1d$','Interpreter','latex')

subplot(6,2,7)
plot(t,q2ds,'r', t,q2df,'*g', t, q2d,'b');
ylabel('$q_2d$','Interpreter','latex')
sgtitle(plot_title)

% figure;
% plot(sgrids,L)
% ylabel('L','Interpreter','latex')
% title(plot_title)






