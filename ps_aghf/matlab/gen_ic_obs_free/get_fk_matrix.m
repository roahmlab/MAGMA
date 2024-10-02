function [pos_fk_sto] = get_fk_matrix(init_q, model)
% init_q : (n_times, NB)

[n_times, NB] = size(init_q);
pos_fk_sto = zeros(n_times, NB, 3);
for ii = 1 : model.NB
    for jj = 1 : n_times
        % fprintf("ii: %d \t jj: %d \n", ii, jj)
        [~, pos_fk_sto(jj, ii, :)] = spatialForwardKinematics(model, ...
            init_q(jj, :), ii, 0);
    end
end

end