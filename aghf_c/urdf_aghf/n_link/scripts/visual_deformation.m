fn = "symbolic_smax=1_lambda=100.mat";
FP_BASE = "/home/cesarch/repos/AGHF";
FOLDER_CKP = "ckp/3link_batch_v3";

loaded_struct = load(FOLDER_CKP  + "/" + fn);
res =loaded_struct.x;
sol = res.sol;
% plot_ini_end_curve(res, [], 1, 2, 1, 37)

figure                                     
hf_sol =sol;
state_1 = 7;
state_2 = 8;

X=hf_sol(1,:,state_1);
Y=hf_sol(1,:,state_2);
h3=plot(X,Y,'k','LineWidth',2);
grid o;
title('2D configuration space curve');
xlabel('th1');
ylabel('th2');
hold on;
pause;

for i=1:37
    X=hf_sol(i,:,state_1);h3.XDataSource='X';
    Y=hf_sol(i,:,state_2);h3.YDataSource='Y';
    refreshdata(h3,'caller');
    drawnow;
    pause(0.05);
end


function plot_ini_end_curve(res_1, res_2, idx_1, idx_2, fig_num, end_idx)
    figure(fig_num);

    X_ini = res_1.sol(1, :, idx_1);
    Y_ini = res_1.sol(1, :, idx_2);
    plot(X_ini, Y_ini, 'k', 'Linewidth' , 2); hold on;

    X_1 = res_1.sol(end_idx, :, idx_1);
    Y_1 = res_1.sol(end_idx, :, idx_2);
    plot(X_1, Y_1, 'b', 'Linewidth' , 2); hold on;

    if ~ isempty(res_2)
        X_2 = res_2.sol(end, :, idx_1);
        Y_2 = res_2.sol(end, :, idx_2);
        plot(X_2, Y_2, 'r', 'Linewidth' , 2); hold on;

        legend("initial curve", strcat("lambda=", string(res_1.lambda)), ...
            strcat("lambda=", string(res_2.lambda)));
    else
        legend("initial curve", strcat("lambda=", string(res_1.lambda)) );
    end

    title('Curve of state: ' + string(idx_1) + "-" + string(idx_2))


end