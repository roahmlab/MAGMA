% we load scenario_1.mat to scenario_100.mat
% and save a copy with name scenario_1_no_obs.mat 
% that has no obstacles

for ii = 1 : 100
    fprintf(" %d/ 100 \n ", ii);
    fn = "scenario_" + num2str(ii) + ".mat";
    new_fn = "scenario_" + num2str(ii) + "_no_obs" + ".mat";
    data = load(fn);
    % data = rmfield(data, "obs_mat_values");
    save(new_fn, 'q_traj', 'qd_end', 'qd_start');
end