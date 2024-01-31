%% Load in crocoddyl and PS-AGHF csvs with u^2

croc_csv = readtable('croco_kinova_no_obs_all_worlds_norm_u2.csv');
aghf_csv = readtable('kinova_no_obs_grid_search_selected_set_all_worlds_table_norm_u2.csv');

%% get AGHF params
filename_in_csv = strcat(aghf_csv.scenario_name,'_');
params_idxes = find(contains(aghf_csv.file_name,filename_in_csv(1)));
aghf_csv_struct = struct;

fields = strcat('k',extractBetween(aghf_csv.file_name(params_idxes),'k','_t'));

fields2 = strrep(fields, '=', '');
fields2 = strrep(fields2, '.', 'p');
for ii = 1:length(fields)
    param_idxes_full = find(contains(aghf_csv.file_name,fields(1)));
    aghf_csv_struct.(fields2{ii}) = aghf_csv(param_idxes_full,:);
end

%% 
for i = 1:height(aghf_csv)
    
    croc_csv_idx = find(contains(croc_csv.filenames,filename_in_csv(i)));
    AGHF_csv_idx = find(contains(aghf_csv.file_name,filename_in_csv(i)));

    croc_norm_u = croc_csv.norm_u2(croc_csv_idx);


end