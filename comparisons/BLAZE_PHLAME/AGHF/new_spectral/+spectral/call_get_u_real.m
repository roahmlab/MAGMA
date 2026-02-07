function [u_real] = call_get_u_real(get_u_real, Q_mat, Qd_mat, Qdd_mat, NB)
    cell_args = cell(3 * NB, 1);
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
    u_real = get_u_real(cell_args{ : });
end