%% Compare ALM vs No ALM Results (Overlay per k value)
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
n_k = length(k_list);

%% 1. Average Invalid Control Cost - Overlay per k
fig_avg = figure('Name', 'Average Invalid Control Cost - Per k Comparison', 'Position', [100 100 1400 800]);

for k_idx = 1:n_k
    subplot(2, 3, k_idx);
    hold on;
    
    plot(results_no_alm(k_idx).tau, results_no_alm(k_idx).avg_u_ci_cost, ...
        'b-', 'LineWidth', 2, 'DisplayName', 'No ALM');
    plot(results_with_alm(k_idx).tau, results_with_alm(k_idx).avg_u_ci_cost, ...
        'r-', 'LineWidth', 2, 'DisplayName', 'With ALM');
    
    xlabel('τ (pseudo-time)');
    ylabel('Average ||u_{ci}||^2');
    title(sprintf('k = %.0e', k_list(k_idx)));
    legend('Location', 'best');
    grid on;
    set(gca, 'YScale', 'log');
end

sgtitle('Average Invalid Control Cost vs Integration Progress');
savefig(fig_avg, 'comparison_avg_u_ci_cost_overlay.fig');
saveas(fig_avg, 'comparison_avg_u_ci_cost_overlay.png');

%% 2. Maximum Invalid Control Cost - Overlay per k
fig_max = figure('Name', 'Maximum Invalid Control Cost - Per k Comparison', 'Position', [100 100 1400 800]);

for k_idx = 1:n_k
    subplot(2, 3, k_idx);
    hold on;
    
    plot(results_no_alm(k_idx).tau, results_no_alm(k_idx).max_u_ci_cost, ...
        'b-', 'LineWidth', 2, 'DisplayName', 'No ALM');
    plot(results_with_alm(k_idx).tau, results_with_alm(k_idx).max_u_ci_cost, ...
        'r-', 'LineWidth', 2, 'DisplayName', 'With ALM');
    
    xlabel('τ (pseudo-time)');
    ylabel('Max ||u_{ci}||^2');
    title(sprintf('k = %.0e', k_list(k_idx)));
    legend('Location', 'best');
    grid on;
    set(gca, 'YScale', 'log');
end

sgtitle('Maximum Invalid Control Cost vs Integration Progress');
savefig(fig_max, 'comparison_max_u_ci_cost_overlay.fig');
saveas(fig_max, 'comparison_max_u_ci_cost_overlay.png');

%% 3. Combined Invalid Control - Overlay per k
fig_combined = figure('Name', 'Combined Invalid Control - Per k Comparison', 'Position', [100 100 1400 800]);

for k_idx = 1:n_k
    subplot(2, 3, k_idx);
    hold on;
    
    if isfield(results_no_alm, 'avg_u_ci_combined') && isfield(results_with_alm, 'avg_u_ci_combined')
        plot(results_no_alm(k_idx).tau, results_no_alm(k_idx).avg_u_ci_combined, ...
            'b-', 'LineWidth', 2, 'DisplayName', 'No ALM');
        plot(results_with_alm(k_idx).tau, results_with_alm(k_idx).avg_u_ci_combined, ...
            'r-', 'LineWidth', 2, 'DisplayName', 'With ALM');
        
        xlabel('τ (pseudo-time)');
        ylabel('Average |u_{ci,1}| + |u_{ci,2}|');
        title(sprintf('k = %.0e', k_list(k_idx)));
        legend('Location', 'best');
        grid on;
        set(gca, 'YScale', 'log');
    else
        text(0.5, 0.5, 'Data not available', 'HorizontalAlignment', 'center');
    end
end

sgtitle('Combined Invalid Control vs Integration Progress');
savefig(fig_combined, 'comparison_combined_u_ci_overlay.fig');
saveas(fig_combined, 'comparison_combined_u_ci_overlay.png');

%% Print comparison statistics
fprintf('\n=== COMPARISON STATISTICS ===\n');
fprintf('%-10s | %-20s | %-20s | %-15s\n', 'k value', 'No ALM (final)', 'With ALM (final)', 'Improvement');
fprintf('%s\n', repmat('-', 1, 80));

for k_idx = 1:length(k_list)
    no_alm_final = results_no_alm(k_idx).avg_u_ci_cost(end);
    with_alm_final = results_with_alm(k_idx).avg_u_ci_cost(end);
    improvement = (no_alm_final - with_alm_final) / no_alm_final * 100;
    
    fprintf('%.0e  | %.6e         | %.6e         | %.2f%%\n', ...
        k_list(k_idx), no_alm_final, with_alm_final, improvement);
end