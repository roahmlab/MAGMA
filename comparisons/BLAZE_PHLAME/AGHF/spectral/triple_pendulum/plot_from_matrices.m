
function plot_from_matrices(NB, q_matrix, x_fwd_matrix, t, fig_num, N_vec, separately)
    % x_fwd [q1; q2; q3; q1d; q2d; q3d], same for q_matrix

if nargin <= 6
    separately = false;
end

N = size(q_matrix, 3); % number of basis functions

if ~separately
    figure(fig_num)
end

for idx_N = 1 : N 
    if separately
        figure(fig_num + idx_N - 1);
    end
    for ii = 1 : 2 * NB
        subplot(2, NB, ii);
        hold on;
        plot(t, x_fwd_matrix(:, ii, idx_N), 'DisplayName', "fwd soln, " + "# basis N = "  + num2str(N_vec(idx_N)) ); 
        plot(t, q_matrix(:, ii, idx_N), 'DisplayName', "pde soln, " + "# basis N = "  + num2str(N_vec(idx_N)) );
        hold off;
        if ii <= NB
            title("q" + num2str(ii) );
        else
            title("qd" + num2str(ii-NB) );
        end
        legend;
    end
end
  

end