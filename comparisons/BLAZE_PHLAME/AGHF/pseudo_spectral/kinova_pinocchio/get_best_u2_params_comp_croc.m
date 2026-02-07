%% Load in crocoddyl and PS-AGHF csvs with u^2

croc_csv = readtable('croco_kinova_no_obs_all_worlds_norm_u2.csv');
aghf_csv = readtable('kinova_no_obs_grid_search_selected_set_all_worlds_table_norm_u2.csv');

%% get AGHF params
% filename_in_csv = strcat(aghf_csv.scenario_name,'_'); %read in raw file names
n=100; %number of worlds
filename_in_csv = generateCellArray(n);

params_idxes = find(contains(aghf_csv.file_name,filename_in_csv(1)));
aghf_csv_struct = struct;

fields = strcat('k',extractBetween(aghf_csv.file_name(params_idxes),'k','_t'));

fields2 = strrep(fields, '=', '');
fields2 = strrep(fields2, '.', 'p');
for ii = 1:length(fields)
    param_idxes_full = find(contains(aghf_csv.file_name,fields(ii)));
    aghf_csv_struct.(fields2{ii}) = aghf_csv(param_idxes_full,:);
end

aghf_csv_struct.norm_u = cell(1,length(fields2));
aghf_csv_struct.norm_u(:) = {zeros(height(croc_csv),1)};
aghf_csv_struct.t_solve = cell(1,length(fields2));
aghf_csv_struct.t_solve(:) = {zeros(height(croc_csv),1)};
croc_norm_u = zeros(height(croc_csv),1);
croc_solve_time = zeros(height(croc_csv),1);

%% 
for i = 1:height(croc_csv)
    
    croc_csv_idx = find(contains(croc_csv.filenames,filename_in_csv(i)));
    for jj = 1 : (length(fieldnames((aghf_csv_struct)))-2)
        AGHF_csv_idx = find(contains(aghf_csv_struct.(fields2{jj}).file_name,filename_in_csv(i)));
        aghf_csv_struct.(fields2{jj}).file_name(AGHF_csv_idx);
        aghf_csv_struct.norm_u{jj}(i) = aghf_csv_struct.(fields2{jj}).norm_u2(AGHF_csv_idx);
        aghf_csv_struct.t_solve{jj}(i) = aghf_csv_struct.(fields2{jj}).t_solve(AGHF_csv_idx);
    end

    croc_norm_u(i) = croc_csv.norm_u2(croc_csv_idx);
    croc_solve_time(i) = croc_csv.solve_time(croc_csv_idx);

end

%% Plot best parameters

figure
plot(croc_norm_u,'r--','LineWidth',3); hold on;

for i = 1: length(fields2)
    plot(aghf_csv_struct.norm_u{i},'-o','LineWidth',2);
    hold on
end
ylabel('\int u^2')
xlabel('Worlds')
croc_legend_element = {'crocoddyl'};
legendcell = [croc_legend_element;fields2];
legend(legendcell{:})
set(gca, 'YScale', 'log')

%%
figure
plot(croc_solve_time,'r--','LineWidth',3); hold on;

for i = 1: length(fields2)
    plot(aghf_csv_struct.t_solve{i},'-o','LineWidth',2);
    hold on
end
ylabel('Solve time')
xlabel('Worlds')
croc_legend_element = {'crocoddyl'};
legendcell = [croc_legend_element;fields2];
legend(legendcell{:})
set(gca, 'YScale', 'log')

%% Get means over all the worlds
mean_croc_norm_u = mean(croc_norm_u);
mean_croc_t = mean(croc_solve_time);
std_croc_u = std(croc_norm_u);
std_croc_t = std(croc_solve_time);

means_AGHF_u = zeros(7,1);
means_AGHF_t = zeros(7,1);
std_AGHF_u = zeros(7,1);
std_AGHF_t = zeros(7,1);

for i = 1:length(fields2)
    means_AGHF_t(i) = mean(aghf_csv_struct.t_solve{i});
    means_AGHF_u(i) = mean(aghf_csv_struct.norm_u{i});
    std_AGHF_t(i) = mean(aghf_csv_struct.t_solve{i});
    std_AGHF_u(i) = mean(aghf_csv_struct.norm_u{i});
end

%% Generate box and whisker plots

box_whisker_u_data = croc_norm_u;
box_whisker_t_data = croc_solve_time;
croc_legend_element = {'crocoddyl'};
box_legendcell = croc_legend_element;
for i = 1: length(fields2)
    box_whisker_u_data = [box_whisker_u_data,aghf_csv_struct.norm_u{i}];
    box_whisker_t_data = [box_whisker_t_data,aghf_csv_struct.t_solve{i}];
    box_legendcell = [box_legendcell;fields2{i}];
end

figure; boxplot(box_whisker_u_data,'Notch','on','Labels',box_legendcell); title('\int u^2')
figure; boxplot(box_whisker_t_data,'Notch','on','Labels',box_legendcell); title('Solve Time')

%% helper functions
function arrayResult = generateCellArray(n)
    arrayResult = arrayfun(@(x) sprintf('world_%d_', x), 1:n, 'UniformOutput', false);
end