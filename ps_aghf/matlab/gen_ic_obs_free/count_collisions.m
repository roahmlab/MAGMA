function n_collisions = count_collisions(model, fp_mat_soln)
% COMPLETELY UNTESTED CODE

% robot: output of importrobot
% model: output of create_model_from_urdf
% fp_mat_soln: output of the aghf

data = load(fp_mat_soln);

obstacles = data.obstacles;
[n_obstacles, ~] = size(obstacles);
q_traj_fwd = data.q_traj_fwd;


q_matrix = get_fk_matrix( q_traj_fwd, model );


n_collisions = 0;
for ii = 1 : n_obstacles
    obs_center = obstacles(ii,  1 : 3).';
    obs_radius = obstacles( ii, 4 ).';
    obs_center = reshape(obs_center, [1, 1, 3]);
    diff = q_matrix - obs_center;
    l2_norm = vecnorm( diff, 2, 3 );
    is_collision = double( any( l2_norm(:) < obs_radius ) );
    n_collisions = n_collisions + is_collision;
    
end



end