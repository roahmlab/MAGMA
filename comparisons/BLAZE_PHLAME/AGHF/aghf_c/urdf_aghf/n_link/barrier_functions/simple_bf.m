function bfv = simple_bf(pos_ef, mat_ci, vec_Ri, vec_ri)
    % See: https://arxiv.org/abs/1901.10094 equation 6
    % Input:
    % -----
    % pos_ef: position of the end efector : (3, 1)
    % mat_ci: [c1; ...; cm], each column is a position vector of the centroid of the obstacle
    % Ri: [R1, ..., Rm], external radii, if outside the ball we penalize
    % ri: [r1, ..., rm], internail radii, actual obstacle
    % Output: 
    % ------
    % bfv: float: barrier function value
    n_obstacles = size(mat_ci, 2); 
    bfv = 1;
    
    for ii = 1 : n_obstacles
        ci = mat_ci(:, ii);
        ri = vec_ri(ii);
        Ri = vec_Ri(ii);
        dif_sq = (norm(pos_ef - ci, 2))^2;
        num = dif_sq - Ri ^2;
        den = dif_sq - ri ^ 2;
        lhs = num / den;
        bfv = bfv + (min(0, lhs))^2;
    end
end