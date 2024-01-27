function [H, H_dot, dg1, dg2, dg3] = get_D_Ddot_dgs_crb_coder(N, jtype, Xtree, parent, ...
    I, transmissionInertia, q, qd, xd_p2, Fd_mat)

% This function is designed for q a matrix where each column represents a q at a different time
qpoints = size(q, 2);

H = zeros(N, N, qpoints);
H_dot = zeros(N, N, qpoints);
dg1 = zeros(2*N, qpoints);
dg2 = zeros(2*N, qpoints);
dg3 = zeros(2*N, qpoints);

for i = 1 : qpoints
    [H_i, ~, H_dot_i, dg1_i, dg2_i, dg3_i] = get_D_D_dot_dgs_coder_qi(N, jtype, Xtree, parent, I, ...
        transmissionInertia, q(:, i), qd(:, i), xd_p2(:, i), Fd_mat(:, i));
    H(:, :, i) = H_i;
    H_dot(:, :, i) = H_dot_i;
    dg1(:, i) = dg1_i;
    dg2(:, i) = dg2_i;
    dg3(:, i) = dg3_i;
end

end