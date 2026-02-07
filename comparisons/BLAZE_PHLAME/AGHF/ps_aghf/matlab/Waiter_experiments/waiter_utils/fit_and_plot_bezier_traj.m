function [opt_coeffs, q_fitted_arr, qd_fitted_arr, qdd_fitted_arr, u_fitted_arr, full_coeffs] = fit_and_plot_bezier_traj(t,q,qd,qdd,u,t_finer,degree, init_cons, fin_cons, super_plot_on)

    if nargin < 10
        super_plot_on = 1;
    end

    opt_coeffs.q = zeros((degree+1-init_cons-fin_cons)*size(q,1),1);
    opt_coeffs.qd = zeros((degree+1-init_cons-fin_cons)*size(qd,1),1);
    opt_coeffs.qdd = zeros((degree+1-init_cons-fin_cons)*size(qdd,1),1);
    opt_coeffs.u = zeros((degree+1-init_cons-fin_cons)*size(qdd,1),1);

    full_coeffs.q = zeros((degree+1)*size(q,1),1);
    full_coeffs.qd = zeros((degree+1)*size(qd,1),1);
    full_coeffs.qdd = zeros((degree+1)*size(qdd,1),1);
    full_coeffs.u = zeros((degree+1)*size(qdd,1),1);

    q_fitted_arr = zeros(size(q,1), length(t_finer));
    qd_fitted_arr = zeros(size(qd,1), length(t_finer));
    qdd_fitted_arr = zeros(size(qdd,1), length(t_finer));
    u_fitted_arr = zeros(size(u,1), length(t_finer));

    plot_on = 0;
    if super_plot_on
        figure
    end
    for i = 1:size(q,1)
    
        [P, evalBezier, evalAtT] = fit_bezier(t, q(i,:), degree, plot_on);
    
        P_dim = length(P);
        % Evaluate the fitted curve at the original points
        q_fitted = evalAtT(t_finer);
        q_fitted_arr(i,:) = q_fitted;
        opt_coeffs.q((degree+1 - init_cons - fin_cons)*(i-1) + 1 : (degree+1 - init_cons -  fin_cons)*(i), 1) = P(init_cons+1:(P_dim-fin_cons));
        full_coeffs.q((degree+1)*(i-1) + 1 : (degree+1)*(i), 1) = P;
        % Plot original data and fitted curve
        if super_plot_on
            subplot(3,3,i)
            plot(t, q(i,:), 'o', t_finer, q_fitted, '-');
            legend('Original Data', 'Bezier Fit');
            yname = strcat('q',num2str(i));
            xlabel('t'); ylabel(yname);
        end
    
    end
    if super_plot_on
        figure
    end
    for i = 1:size(qd,1)
        
    
        [P, evalBezier, evalAtT] = fit_bezier(t, qd(i,:), degree, plot_on);
    
        P_dim = length(P);
        % Evaluate the fitted curve at the original points
        qd_fitted = evalAtT(t_finer);
        qd_fitted_arr(i,:) = qd_fitted;
        opt_coeffs.qd((degree+1 - init_cons - fin_cons)*(i-1) + 1 : (degree+1 - init_cons -  fin_cons)*(i), 1) = P(init_cons+1:(P_dim-fin_cons));
        full_coeffs.qd((degree+1)*(i-1) + 1 : (degree+1)*(i), 1) = P;    
        
        if super_plot_on
            % Plot original data and fitted curve
            subplot(3,3,i)
            plot(t, qd(i,:), 'o', t_finer, qd_fitted, '-');
            legend('Original Data', 'Bezier Fit');
            yname = strcat('qd',num2str(i));
            xlabel('t'); ylabel(yname);
        end
    
    end

    if super_plot_on
        figure
    end
    for i = 1:size(qdd,1)
        
    
        [P, evalBezier, evalAtT] = fit_bezier(t, qdd(i,:), degree, plot_on);
    
        P_dim = length(P);
        % Evaluate the fitted curve at the original points
        qdd_fitted = evalAtT(t_finer);
        qdd_fitted_arr(i,:) = qdd_fitted;
        opt_coeffs.qdd((degree+1 - init_cons - fin_cons)*(i-1) + 1 : (degree+1 - init_cons -  fin_cons)*(i), 1) = P(init_cons+1:(P_dim-fin_cons));
        full_coeffs.qdd((degree+1)*(i-1) + 1 : (degree+1)*(i), 1) = P;    
        
        if super_plot_on
            % Plot original data and fitted curve
            subplot(3,3,i)
            plot(t, qdd(i,:), 'o', t_finer, qdd_fitted, '-');
            legend('Original Data', 'Bezier Fit');
            yname = strcat('qdd',num2str(i));
            xlabel('t'); ylabel(yname);
        end
        
    end

    if super_plot_on
        figure
    end
    for i = 1:size(u,1)
        
    
        [P, evalBezier, evalAtT] = fit_bezier(t, u(i,:), degree, plot_on);
    
        P_dim = length(P);
        % Evaluate the fitted curve at the original points
        u_fitted = evalAtT(t_finer);
        u_fitted_arr(i,:) = u_fitted;
        opt_coeffs.u((degree+1 - init_cons - fin_cons)*(i-1) + 1 : (degree+1 - init_cons -  fin_cons)*(i), 1) = P(init_cons+1:(P_dim-fin_cons));
        full_coeffs.u((degree+1)*(i-1) + 1 : (degree+1)*(i), 1) = P;
        
        if super_plot_on
            % Plot original data and fitted curve
            subplot(3,3,i)
            plot(t, u(i,:), 'o', t_finer, u_fitted, '-');
            legend('Original Data', 'Bezier Fit');
            yname = strcat('u',num2str(i));
            xlabel('t'); ylabel(yname);
        end
    
    end
end