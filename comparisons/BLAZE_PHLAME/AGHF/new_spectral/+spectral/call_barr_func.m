function [bf_value] = call_barr_func(barr_func, Q_mat, Qd_mat, Qdd_mat, ...
    u_max, x_max, NB)
    % this will only make sense if we have both barrier function for states
    % and for control inputs.
    if isempty(u_max)
        bf_value = [];
    else
        cell_args = cell(NB * 4 + 2 * NB, 1);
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
            cell_args{idx, 1} = u_max(ii);
            idx = idx + 1;
        end
        for ii = 1 : 2*NB
            cell_args{idx, 1} = x_max(ii);
            idx = idx + 1;
        end
        bf_value = barr_func(cell_args{ : }); 
    end
end