%% Compare ALM vs No ALM Results
close all;
clear all;
clc;

% Load both result sets
load('results_no_alm.mat', 'all_k_results', 'k_list');
results_no_alm = all_k_results;
k_list_no_alm = k_list;

load('results_with_alm.mat', 'all_k_results', 'k_list');
results_with_alm = all_k_results;
k_list_with_alm = k_list;

% Verify k_lists match
if ~isequal(k_list_no_alm, k_list_with_alm)
    error('k_list values do not match between ALM and No ALM runs');
end

k_list = k_list_no_alm;
colors = ['b', 'r', 'g', 'm', 'c'];

%% Create side-by-side figures for each metric

% 1. Average Invalid Control Cost
fig_avg = figure('Name', 'Average Invalid Control Cost Comparison', 'Position', [100 100 1400 600]);

subplot(1, 2, 1);
hold on;
for k_idx = 1:length(k_list)
    plot(results_no_alm(k_idx).tau, results_no_alm(k_idx).avg_u_ci_cost, ...
        [colors(k_idx) '-'], 'LineWidth', 2, 'DisplayName', sprintf('k=%.0e', k_list(k_idx)));
end
xlabel('τ (pseudo-time)');
ylabel('Average ||u_{ci}||^2');
title('Without ALM');
legend('Location', 'best');
grid on;
set(gca, 'YScale', 'log');

subplot(1, 2, 2);
hold on;
for k_idx = 1:length(k_list)
    plot(results_with_alm(k_idx).tau, results_with_alm(k_idx).avg_u_ci_cost, ...
        [colors(k_idx) '-'], 'LineWidth', 2, 'DisplayName', sprintf('k=%.0e', k_list(k_idx)));
end
xlabel('τ (pseudo-time)');
ylabel('Average ||u_{ci}||^2');
title('With ALM');
legend('Location', 'best');
grid on;
set(gca, 'YScale', 'log');

sgtitle('Average Invalid Control Cost vs Integration Progress');
savefig(fig_avg, 'comparison_avg_u_ci_cost.fig');
saveas(fig_avg, 'comparison_avg_u_ci_cost.png');

% 2. Maximum Invalid Control Cost
fig_max = figure('Name', 'Maximum Invalid Control Cost Comparison', 'Position', [100 100 1400 600]);

subplot(1, 2, 1);
hold on;
for k_idx = 1:length(k_list)
    plot(results_no_alm(k_idx).tau, results_no_alm(k_idx).max_u_ci_cost, ...
        [colors(k_idx) '-'], 'LineWidth', 2, 'DisplayName', sprintf('k=%.0e', k_list(k_idx)));
end
xlabel('τ (pseudo-time)');
ylabel('Max ||u_{ci}||^2');
title('Without ALM');
legend('Location', 'best');
grid on;
set(gca, 'YScale', 'log');

subplot(1, 2, 2);
hold on;
for k_idx = 1:length(k_list)
    plot(results_with_alm(k_idx).tau, results_with_alm(k_idx).max_u_ci_cost, ...
        [colors(k_idx) '-'], 'LineWidth', 2, 'DisplayName', sprintf('k=%.0e', k_list(k_idx)));
end
xlabel('τ (pseudo-time)');
ylabel('Max ||u_{ci}||^2');
title('With ALM');
legend('Location', 'best');
grid on;
set(gca, 'YScale', 'log');

sgtitle('Maximum Invalid Control Cost vs Integration Progress');
savefig(fig_max, 'comparison_max_u_ci_cost.fig');
saveas(fig_max, 'comparison_max_u_ci_cost.png');

% 3. Combined Invalid Control by Joint
fig_combined = figure('Name', 'Combined Invalid Control Comparison', 'Position', [100 100 1400 600]);

subplot(1, 2, 1);
hold on;
for k_idx = 1:length(k_list)
   
    if isfield(results_no_alm, 'avg_u_ci_combined')
        y_data = results_no_alm(k_idx).avg_u_ci_combined;
    else
        
        warning('avg_u_ci_combined not found in results. Add it to storage.');
        continue;
    end
    
    plot(results_no_alm(k_idx).tau, y_data, ...
        [colors(k_idx) '-'], 'LineWidth', 2, 'DisplayName', sprintf('k=%.0e', k_list(k_idx)));
end
xlabel('τ (pseudo-time)');
ylabel('Average |u_{ci,1}| + |u_{ci,2}|');
title('Without ALM');
legend('Location', 'best');
grid on;
set(gca, 'YScale', 'log');

subplot(1, 2, 2);
hold on;
for k_idx = 1:length(k_list)
    if isfield(results_with_alm, 'avg_u_ci_combined')
        y_data = results_with_alm(k_idx).avg_u_ci_combined;
    else
        warning('avg_u_ci_combined not found in results. Add it to storage.');
        continue;
    end
    
    plot(results_with_alm(k_idx).tau, y_data, ...
        [colors(k_idx) '-'], 'LineWidth', 2, 'DisplayName', sprintf('k=%.0e', k_list(k_idx)));
end
xlabel('τ (pseudo-time)');
ylabel('Average |u_{ci,1}| + |u_{ci,2}|');
title('With ALM');
legend('Location', 'best');
grid on;
set(gca, 'YScale', 'log');

sgtitle('Combined Invalid Control vs Integration Progress');
savefig(fig_combined, 'comparison_combined_u_ci.fig');
saveas(fig_combined, 'comparison_combined_u_ci.png');

%% Print comparison statistics
fprintf('\n=== COMPARISON STATISTICS ===\n');
fprintf('%-10s | %-20s | %-20s | %-15s\n', 'k value', 'No ALM (final)', 'With ALM (final)', 'Improvement');
fprintf('%s\n', repmat('-', 1, 80));

for k_idx = 1:length(k_list)
    no_alm_final = results_no_alm(k_idx).avg_u_ci_combined(end);
    with_alm_final = results_with_alm(k_idx).avg_u_ci_combined(end);
    improvement = (no_alm_final - with_alm_final) / no_alm_final * 100;
    
    fprintf('%.0e  | %.6e         | %.6e         | %.2f%%\n', ...
        k_list(k_idx), no_alm_final, with_alm_final, improvement);
end