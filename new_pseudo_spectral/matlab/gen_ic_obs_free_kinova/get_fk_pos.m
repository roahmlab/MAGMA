function [pos_fk] = get_fk_pos(model, q)

NB = size(q, 1);
pos_fk = zeros(NB, 3);
for ii = 1 : NB
    [~, pos_fk(ii, :)] = spatialForwardKinematics(model, q, ii, 0);
end

end