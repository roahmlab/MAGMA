function [n_value] = call_N_func(N_func, Q_mat, Qd_mat, Qdd_mat, Qddd_mat, ...
    u_max, x_max, NB)
    if isempty(u_max)
        cell_args = cell(NB * 4, 1);
        idx = 1;
        for ii = 1 : NB
            cell_args{idx, 1} = Q_mat(:, ii);
            idx = idx + 1;
        end
        for ii = 1 : NB
            cell_args{idx, 1} = Qd_mat(:, ii);
            idx = idx + 1;
        end
        for ii = 1 : NB
            cell_args{idx, 1} = Qdd_mat(:, ii);
            idx = idx + 1;
        end
        for ii = 1 : NB
            cell_args{idx, 1} = Qddd_mat(:, ii);
            idx = idx + 1;
        end
    else
        cell_args = cell(NB * 5 + 2 * NB, 1);
        idx = 1;
        for ii = 1 : NB
            cell_args{idx, 1} = Q_mat(:, ii);
            idx = idx + 1;
        end
        for ii = 1 : NB
            cell_args{idx, 1} = Qd_mat(:, ii);
            idx = idx + 1;
        end
        for ii = 1 : NB
            cell_args{idx, 1} = Qdd_mat(:, ii);
            idx = idx + 1;
        end
        for ii = 1 : NB
            cell_args{idx, 1} = Qddd_mat(:, ii);
            idx = idx + 1;
        end
        for ii = 1 : NB
            cell_args{idx, 1} = u_max(ii);
            idx = idx + 1;
        end
        for ii = 1 : 2*NB
            cell_args{idx, 1} = x_max(ii);
            idx = idx + 1;
        end             
    end

    n_value = N_func(cell_args{:});
end