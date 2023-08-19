classdef aghf_method < handle
    properties
        NB = 2; % number of links of the system
        Nact = 2; % number of acutated joints
        T = 1.0; % total time for the simulation
        Y0 = []; % Used both by the augmented and the G_i formulation
        Yf = []; % Used both by the augmented and the G_i formulation
        N = 200; % grids of x vs t (time)
        Ns = 200; % grids of x vs s (evolution of curve)
        smax = 100; % max value of s
        lambda = [];
        mass = []; % point mass of the link
        l = []; % length of the link
        folder_sym = []; % where the symbolic functions are stored
        tol_pde = []; % tolerance for the pde
        opts_pde = []; % ode opt tolerance for the pdepe
        tstack = [];
        s = [];
        mass_func = [];
        cor_func = [];
        gravity_func = [];
        get_pL_py = [];
        pde_ic = [];
        state_size = [];
        G = [];
        m = 0;
        B = [];
        model = [];
        urdf_fp = [];
        barrier_func = [];
        fwd_kinematics_func = [];
        K = [];
        nx = [];
        nu = [];
        pL_px_G_i_func = []; % for the G_i method
        pL_pxd_G_i_func = []; % for the G_i method
        name = []; % the name of the method either "state_aug" or "G_i"

    end
   
    methods
        function obj = aghf_method(NB, Nact, T, Y0, Yf, N, Ns, smax, lambda, tol_pde, pde_ic, name)
            obj.NB = NB;
            obj.Nact = Nact;
            obj.T = T;
            obj.Y0 = Y0;
            obj.Yf = Yf;
            obj.N = N;
            obj.Ns = Ns;
            obj.smax = smax;
            obj.lambda = lambda;

            obj.tol_pde = tol_pde;

            obj.tstack = linspace(0, obj.T, obj.N);
            obj.s = [0 logspace(-4, log10(obj.smax), obj.Ns-1)];

            obj.opts_pde = odeset('AbsTol', tol_pde);
            % obj.opts_pde = odeset('AbsTol', 1, 'RelTol', 0.1);


            obj.pde_ic = pde_ic;

            % Riemmanian metric
            obj.G = eye(2*obj.NB + obj.Nact, 2 * obj.NB + obj.Nact);
            obj.G(1:2*obj.NB, 1:2*obj.NB) = obj.G(1:2*obj.NB, 1:2*obj.NB) * obj.lambda;
            obj.m = 0;
            obj.B = eye(obj.Nact); % THIS WON'T WORK WHEN UNDERACTUATED

            % K matrix for the construction of the Riemmanian metric for the G_i method
            obj.nx = NB * 2;
            obj.nu = Nact;
            obj.K = diag([obj.lambda * ones(obj.nx - obj.nu, 1); ones(obj.nu, 1)]);

            if nargin <= 11
                obj.name = 'state_aug';
            else
                obj.name = name;
            end
        end

        function init_symb(obj, mass, l, folder_sym, mass_fn, cor_fn, gravity_fn, partial_lagr_fn)
            obj.mass = mass;
            obj.l = l;
            obj.folder_sym = folder_sym;
            obj.mass_func = str2func(string(mass_fn));
            obj.cor_func = str2func(string(cor_fn));
            obj.gravity_func = str2func(string(gravity_fn));
            obj.get_pL_py = str2func(string(partial_lagr_fn));
        end

        function init_analytic(obj, model)
            obj.model = model;
        end

        function init_analytic_pino(obj, urdf_fp)
            obj.urdf_fp = urdf_fp;
        end

        function init_symb_G_i(obj, pL_px_fn, pL_pxd_fn)
            obj.pL_px_G_i_func = str2func(string(pL_px_fn));
            obj.pL_pxd_G_i_func = str2func(string(pL_pxd_fn));
        end

        function init_obstacles(obj, barrier_func, fwd_kinematics_func)
            % barrier_function is a handle
            % modifies obj.G to reflect the penalty if the state gets too close to an obstacle
            obj.barrier_func = barrier_func;
            obj.fwd_kinematics_func = fwd_kinematics_func;
        end
        
        function [q, qd, u] = get_aug_states(obj, y)
            q = obj.get_q(y);
            qd = obj.get_qd(y);
            u = obj.get_u(y);
        end

        function q = get_q(obj, y)
            q = y(1 : obj.NB);
        end

        function qd = get_qd(obj, y)
            qd = y(obj.NB + 1 : 2 * obj.NB);
        end

        function u = get_u(obj, y)
            u = y(2*obj.NB + 1 : 2 * obj.NB + obj.Nact);
        end

        function G_1 = get_G_1_matrix(obj)
            % G_1 matrix for the G_i formulation
            % For now it is the identity, based on the summersault
            % paper's code
            G_1 = eye(obj.nx);
        end

        function G_2 = get_G_2_matrix(obj, x)
            % FOR NOW: this will only work with the symbolic versions
            % but extending it should be easy.
            % x = [q, qdot], a single vector. Later batch version.
            n = length(x) / 2;
            M = obj.mass_func(obj.mass, obj.l, q);
            F_bar_inv = diag( [eye(n), M] );
            G_2 = F_bar_inv * (obj.K * F_bar_inv);            
        end

        function [sol, elapsed_time] = solve_aghf_G_i(obj, sel_mode)
            % sel_mode: 'symbolic'  -> uses symbolic version (fastest, if you manage to get the symbolics)
            if sel_mode == "symbolic"
                tic;
                sol = pdepe(obj.m, ...
                    @(t, s, y, DyDt) obj.pde_GHF_G_i(t, s, y, DyDt), ...
                    @(t) obj.pde_ic(t, obj.Y0, obj.Yf, obj.T), ...
                    @(tl, xl, tr, xr, s) obj.pde_bc(tl, xl, tr, xr, s), ...
                    obj.tstack, ...
                    obj.s, ...
                    obj.opts_pde);
                elapsed_time = toc;
            else
                error('Currently we only support the symbolic version. See `solve_aghf_G_i`.')
            end

        end

        function [sol, elapsed_time] = solve_aghf(obj, sel_mode)
            % sel_mode: 'symbolic'  -> uses symbolic version (fastest, if you manage to get the symbolics)
            %       'analytic' -> uses analytic version(eigen summation of tensors)
            % 'analytic_pino' -> uses pinocchio to compute matrices of gradients(second fastest)

            if sel_mode == "symbolic"
                tic;
                % fprintf("Using my pdepe solver!! \n");
                sol = pdepe(obj.m, ...% part of the PDE formulation, unrelated to the number of controls
                    @(t, s, y, DyDt) obj.pde_GHF(t, s, y, DyDt), ...
                    @(t) obj.pde_ic(t, obj.Y0, obj.Yf, obj.T),...
                    @(tl, xl, tr, xr, s) obj.pde_bc(tl, xl, tr, xr, s), ...
                    obj.tstack,...
                    obj.s,...
                    obj.opts_pde);
                elapsed_time = toc;
                % sol = my_pdepe(obj.m, ...% part of the PDE formulation, unrelated to the number of controls
                %     @(t, s, y, DyDt) obj.pde_GHF(t, s, y, DyDt), ...
                %     @(t) obj.pde_ic(t, obj.Y0, obj.Yf, obj.T),...
                %     @(tl, xl, tr, xr, s) obj.pde_bc(tl, xl, tr, xr, s), ...
                %     obj.tstack,...
                %     obj.s,...
                %     obj.opts_pde);
                % elapsed_time = toc;                
            elseif sel_mode == "analytic"
                tic;
                sol = pdepe(obj.m, ...% part of the PDE formulation, unrelated to the number of controls
                    @(t, s, y, DyDt) obj.pde_GHF_analytic(t, s, y, DyDt), ...
                    @(t) obj.pde_ic(t, obj.Y0, obj.Yf, obj.T),...
                    @(tl, xl, tr, xr, s) obj.pde_bc(tl, xl, tr, xr, s), ...
                    obj.tstack,...
                    obj.s,...
                    obj.opts_pde);
                elapsed_time = toc;
            elseif sel_mode == "analytic_pino"
                tic;
                sol = pdepe(obj.m, ...% part of the PDE formulation, unrelated to the number of controls
                    @(t, s, y, DyDt) obj.pde_GHF_analytic_pino(t, s, y, DyDt), ...
                    @(t) obj.pde_ic(t, obj.Y0, obj.Yf, obj.T),...
                    @(tl, xl, tr, xr, s) obj.pde_bc(tl, xl, tr, xr, s), ...
                    obj.tstack,...
                    obj.s,...
                    obj.opts_pde);
                elapsed_time = toc;       
            end
        end

        function [c, f, a] = pde_GHF_G_i(obj, t, s, y, DyDt)
            q = y(1 : obj.NB);
            qd = y(obj.NB+1 : 2*obj.NB);
            % x = [q; qd];
            yd = DyDt;
            
            c = diag(obj.get_G_1_matrix());
            f = obj.pL_pxd_G_i_func(q, qd, yd, obj.lambda, obj.l, obj.mass);
            a = -obj.pL_px_G_i_func(q, qd, yd, obj.lambda, obj.l, obj.mass);
        end

        function [c, f, a] = pde_GHF(obj, t, s, y, DyDt)
            q = y(1 : obj.NB);
            qd = y(obj.NB+1 : 2*obj.NB);
            u = y(2*obj.NB+1 : end);
            
            M = obj.mass_func(obj.mass, obj.l, q);
            C = obj.cor_func(obj.mass, obj.l, q, qd);
            g = obj.gravity_func(obj.mass, obj.l, q); %gravity vector
            
            qdd = M \ (obj.B*u - C*qd -g);
            
            Fd = [qd;
                  qdd;
                  zeros(obj.Nact,1)];
            
            yd = DyDt;

            %Lagrangian Derivatives
            dL_dyd = obj.G * (yd - Fd);
            dL_dy = obj.get_pL_py(q, qd, u, yd, obj.lambda, obj.l, obj.mass);
            
            c = diag(obj.G); %Column vector of Riemmannian Metric diagonal terms
            f = dL_dyd;
            a = -dL_dy;            
        end

        function dL_dy = get_pL_py_symbolic_wrapped(obj, y, yd)
            [q, qd, u] = obj.get_aug_states(y);
            dL_dy = obj.get_pL_py(q, qd, u, yd, obj.lambda, obj.l, obj.mass);
        end

        function Fd = get_Fd_symbolic(obj, y)
            [q, qd, u] = obj.get_aug_states(y);
            M = obj.mass_func(obj.mass, obj.l, q);
            C = obj.cor_func(obj.mass, obj.l, q, qd);
            g = obj.gravity_func(obj.mass, obj.l, q); %gravity vector
            qdd = M \ (obj.B*u - C*qd -g);
            Fd = [qd;
                  qdd;
                  zeros(obj.Nact,1)];            
        end

        % corresponds to the analytic version
        function [c, f, a] = pde_GHF_analytic(obj, t, s, y, DyDt)
            q = y(1 : obj.NB);
            qd = y(obj.NB+1 : 2*obj.NB);
            u = y(2*obj.NB+1 : end);
            
            ud = DyDt(2*obj.NB + 1 : end);
            [M, C, dM_dq, dC_dx] = differentiate_FDcrb(obj.model, q, qd);
            
            F_d = zeros(2*obj.NB + obj.Nact, 1);
            F_d(1 : obj.NB) = qd;
            qdd = M \ (obj.B*u - C);
            F_d(obj.NB + 1 : 2 * obj.NB) = M \ (obj.B*u - C);

            pL_pyd = obj.G*(DyDt - F_d);
            y_dot = DyDt;
            pL_py = obj.get_pL_py_ein(M, C, dM_dq, dC_dx, obj.NB, obj.Nact, obj.B, ...
                qd, qdd, u, ud, obj.G, y_dot);
            
            c = diag(obj.G);
            f = pL_pyd;
            a = -pL_py;
        end

        function [c, f, a] = pde_GHF_analytic_pino(obj, t, s, y, DyDt)
            q = y(1 : obj.NB);
            qd = y(obj.NB+1 : 2*obj.NB);
            u = y(2*obj.NB+1 : end);
            ud = DyDt(2*obj.NB + 1 : end);
            y_dot = DyDt;

            [qdd, p_qdd_p_q, p_qdd_p_qd, p_qdd_p_tau] = differentiate_FDab_mex(obj.urdf_fp, ...
                q, qd, u);
            F_d = [qd; qdd; zeros(obj.Nact, 1)];

            pL_pyd = obj.G*(DyDt - F_d);
            pL_py = obj.get_pL_py_pino(p_qdd_p_q, p_qdd_p_qd, p_qdd_p_tau, F_d, y_dot);

            c = diag(obj.G);
            f = pL_pyd;
            a = -pL_py;
        end

        function [pl, ql, pr, qr] = pde_bc(obj, tl, xl, tr, xr, s)
            pl = xl - obj.Y0;
            ql = zeros(length(obj.Y0), 1);
            
            pr = xr - obj.Yf;
            qr = zeros(length(obj.Y0), 1);
        end

        function res = get_res(obj, sel_mode)
            % SHOULD ALSO STORE THE MODEL PATH AT LEAST
            if obj.name == "state_aug"
                [sol, elapsed_time] = solve_aghf(obj, sel_mode);
            elseif obj.name == "G_i"
                [sol, elapsed_time] = solve_aghf_G_i(obj, sel_mode);
            else
                error("Only `state_aug` and `G_i` are obj.name valid names.");
            end
            res = struct("Y0", obj.Y0, "Yf", obj.Yf, "T", obj.T, "N", obj.N, "Ns", obj.Ns, ...
                "lambda", obj.lambda, "smax", obj.smax, "de_opts", obj.opts_pde,...
                "m", obj.m, "n", obj.NB, "m_dim", obj.Nact, "tstack", obj.tstack, "G", obj.G,...
                "B", obj.B, "model", [], "sol", sol, "elapsed_time", ...
                elapsed_time);            
        end

        function [Y_sol, Yd_sol, X_sol, Xd_sol, U_sol, Ud_sol, U_full, bufull, tnew] = get_result_Y(obj, sol, intgrids)
            
            % U_full is only used by the G_i method.
            % U_full will be of dimension(size(obj.Y0), size(obj.tstack))
            % The first dimension, obj.Y0, is due to a matrix inversion trick to extract
            % the control inputs. Thus, the first obj.NB * 2 inputs in each column of U_full
            % correspond to fictitious controls(product of the method) and the last obj.Nact
            % are the actual controls.
            % When forward simulating only consider the real controls, the other ones are being stored
            % as a way to remember to existence of this effect.
            
            % `intgrids` is only used in the AGHF G_i version
            sz_y = length(obj.Y0);
            
            U_full = zeros(sz_y, length(obj.tstack));
            U_sol = [];
            Ud_sol = [];

            % ugly hack to encompass for the other method
            bufull = [];
            tnew = [];

            % Extracting out inputs and forward simulating dynamics
            Y_sol = zeros(sz_y, obj.N);
            Yd_sol = zeros(sz_y, obj.N);

            for ii = 1 : (sz_y)
                [qi, dqi] = pdeval(obj.m, obj.tstack, sol(end, :, ii), obj.tstack);
                Y_sol(ii, :) = qi;
                Yd_sol(ii, :) = dqi;
            end

            X_sol = Y_sol(1 : 2*obj.NB, :);
            Xd_sol = Yd_sol(1 : 2*obj.NB, :);

            if obj.name == "state_aug"
                U_sol = Y_sol(2*obj.NB+1 : end, :);
                Ud_sol = Yd_sol(2*obj.NB+1 : end, :);
            elseif obj.name == "G_i"
                % we will obtain control signals at `obj.tstack` points
                % U_sol = zeros(obj.Nact, obj.N);
                % Ud_sol = zeros(obj.Nact, obj.N);
                % 
                % for ii = 1 : obj.N
                %     x = Y_sol(:, ii);
                %     xd = Yd_sol(:, ii);
                %     q = x(1 : obj.Nact);
                %     qd = x(obj.Nact + 1 : end);R
                %     [F_bar_inv, F_d] = obj.get_F_bar_inv_F_d(q, qd);
                % 
                %     temp = F_bar_inv * (xd - F_d);
                %     U_sol(:, ii) =  temp(1 : obj.Nact);
                % end
                % ADD THIS HERE

                % display('solution found, generatating path and other outputs...');
                tpoints_new = intgrids; 
                budrift = zeros(obj.Nact, tpoints_new);
                bufull = zeros(2 * obj.NB, tpoints_new);
                tnew = linspace(0, obj.T, tpoints_new);
                p = zeros(2 * obj.NB, tpoints_new);

                for i = 1 : 2 * obj.NB
                    p(i, :) = spline(obj.tstack, real(sol(end, :, i)), tnew);
                end
                
                t0 = 0;
                x_state_init = p(:, 1);
                q_0 = x_state_init(1 : obj.Nact);
                qd_0 = x_state_init(obj.Nact + 1 : end);
                [~, drift0] = obj.get_F_bar_inv_F_d(q_0, qd_0);

                dp = [drift0 diff(p.') .'/ (obj.T / (tpoints_new - 1))];
                
                for i = 1 : tpoints_new
                    q = p(1 : obj.Nact, i);
                    qd = p(obj.Nact + 1 : end, i);
                    [F_bar_inv, drift] = obj.get_F_bar_inv_F_d(q, qd);
                    bufull(:, i) = F_bar_inv * ( dp(:, i) - drift );
                    budrift(:, i) = bufull( obj.Nact + 1 : end, i); % this might not work for underactuated
                end
                
                U_full = interp1(tnew, bufull', obj.tstack);
                U_full = U_full';


            end
        end

        % function [Y_sol, Yd_sol, X_sol, Xd_sol, U_sol, Ud_sol] = get_result_Y_indexed(obj, sol, index)
        %     % Extracting out inputs and forward simulating dynamics
        %     % The state is extracted at `index` of the deformation, if index=end then we
        %     % are extracting the final solution
        %     % NOTE: This and `get_result_Y` should be merged into one function.
        % 
        %     sz_y = length(obj.Y0);
        % 
        %     Y_sol = zeros(sz_y, obj.N);
        %     Yd_sol = zeros(sz_y, obj.N);
        % 
        %     for ii = 1 : (sz_y)
        %         [qi, dqi] = pdeval(obj.m, obj.tstack, sol(index, :, ii), obj.tstack);
        %         Y_sol(ii, :) = qi;
        %         Yd_sol(ii, :) = dqi;
        %     end
        % 
        %     X_sol = Y_sol(1 : 2*obj.NB, :);
        %     Xd_sol = Yd_sol(1 : 2*obj.NB, :);
        % 
        %     if obj.name == "state_aug"
        %         U_sol = Y_sol(2*obj.NB+1 : end, :);
        %         Ud_sol = Yd_sol(2*obj.NB+1 : end, :);
        %     elseif obj.name == "G_i"
        %         % we will obtain control signals at `obj.tstack` points
        %         U_sol = zeros(obj.Nact, obj.N);
        %         Ud_sol = zeros(obj.Nact, obj.N);
        % 
        %         for ii = 1 : obj.N
        %             x = Y_sol(:, ii);
        %             xd = Yd_sol(:, ii);
        %             q = x(1 : obj.Nact);
        %             qd = x(obj.Nact + 1 : end);
        %             [F_bar_inv, F_d] = obj.get_F_bar_inv_F_d(q, qd);
        % 
        %             U_sol(:, ii) =  F_bar_inv(obj.NB + 1 : end, obj.NB + 1 : end) * (xd - F_d);
        %         end
        % 
        %     end
        % end

        function [F_bar_inv, F_d] = get_F_bar_inv_F_d(obj, q, qd)
            % This function is only used by the G_i aghf implementation
            M = obj.mass_func(obj.mass, obj.l, q);
            C = obj.cor_func(obj.mass, obj.l, q, qd);
            g = obj.gravity_func(obj.mass, obj.l, q); %gravity vector
            Dinv = M^(-1);
            F_bar_inv = blkdiag(eye(obj.NB), M);
            F_d = [qd; -Dinv*(C*qd + g)];
        end


        function dxdt = ode_func(obj, t, x, sel_mode, U_sol)
            q = x(1 : obj.NB);
            qd = x(obj.NB + 1 : 2 * obj.NB);
            
            if nargin > 4
                if t == obj.tstack(end)
                    index_stack = find(obj.tstack>=t);
                else
                    index_stack = find(obj.tstack>t);
                end
                index = index_stack(1) - 1;
                u = U_sol(:, index);
            else
                u = zeros(obj.Nact, 1);
            end

            if sel_mode == "symbolic"
                M = obj.mass_func(obj.mass, obj.l, q);
                C = obj.cor_func(obj.mass, obj.l, q, qd);
                g = obj.gravity_func(obj.mass, obj.l, q); %gravity vector
                qdd = M \ (obj.B*u - C*qd -g);
            elseif sel_mode == "analytic"
                [M, C, ~, ~] = differentiate_FDcrb(obj.model, q, qd);
                qdd = M \ (obj.B*u - C);
            elseif sel_mode == "analytic_pino"
                qdd = differentiate_FDab_mex(obj.urdf_fp, q, qd, u);
            end

            dxdt = [qd; qdd];
        end

        function [t, X_ode] = get_fwd_dyn(obj, sel_mode, Y_sol)
            x0 = obj.Y0( 1 : 2 * obj.NB);
            if nargin > 2
                U_sol = Y_sol(2 * obj.NB + 1 : end, :);
                [t, X_ode] = ode15s(@(t, x) obj.ode_func(t, x, sel_mode, U_sol), obj.tstack, x0);
            else
                [t, X_ode] = ode15s(@(t, x) obj.ode_func(t, x, sel_mode), obj.tstack, x0);
            end
        end

        function dxdt = ode_func_G_i(obj, t, x, sel_mode, bufull, tnew)
            q = x(1 : obj.NB);
            qd = x(obj.NB + 1 : 2 * obj.NB);
            

            if t == tnew(end)
                index_stack = find(tnew >= t);
            else
                index_stack = find(tnew > t);
            end
            index = index_stack(1) - 1;
            bu = bufull(:, index);
            % u_fict = bu(1 : obj.Nact); this fixed the state
            u = bu(obj.Nact + 1 : end);
            
            if sel_mode == "symbolic"
                M = obj.mass_func(obj.mass, obj.l, q);
                C = obj.cor_func(obj.mass, obj.l, q, qd);
                g = obj.gravity_func(obj.mass, obj.l, q); %gravity vector
                qdd = M \ (obj.B*u - C*qd -g);
            end

            dxdt = [qd ; qdd];
        end

        % for the G_i method
        function [t, X_ode] = get_fwd_dyn_G_i(obj, sel_mode, bufull, tnew)
            x0 = obj.Y0( 1 : 2 * obj.NB);

            [t, X_ode] = ode15s(@(t, x) obj.ode_func_G_i(t, x, sel_mode, bufull, tnew), obj.tstack, x0);

            % tt = t0 + i*(T/(xpoints_new-1));
            % cBfull = get_F(tt,xfull(:,i));
            % cBdrift_full = get_F(tt,xdrift(:,i));
            % cBdrift = cBdrift_full(:,(end-M+1):end);
            % drift = get_f(tt,xdrift(:,i));
            % drift_full = get_f(tt,xfull(:,i));
            %xdrift(:,i+1) = xdrift(:,i) + ( drift + cBdrift*budrift(:,i) )*(xnew(i+1)-xnew(i));
            %xfull(:,i+1) = xfull(:,i) + ( drift_full + cBfull*bufull(:,i) )*(xnew(i+1)-xnew(i))            
        end

        function [t, X_ode] = get_fwd_dyn_explicit_control(obj, sel_mode, U_sol)
            % U_sol has to be (obj.N, obj.Nact)
            x0 = obj.Y0( 1 : 2 * obj.NB);
            if nargin > 2
                [t, X_ode] = ode15s(@(t, x) obj.ode_func(t, x, sel_mode, U_sol), obj.tstack, x0);
            else
                [t, X_ode] = ode15s(@(t, x) obj.ode_func(t, x, sel_mode), obj.tstack, x0);
            end
        end

        function pL_py = get_pL_py_pino(obj, p_qdd_p_q, p_qdd_p_qd, p_qdd_p_tau, F_d, y_dot)
            n = obj.NB;
            m_dim = obj.Nact;
            pF_d_py = zeros(2*n + m_dim, 2*n+m_dim);
            pF_d_py(1 : n, n + 1 : 2 * n) = eye(n);
            Z = [p_qdd_p_q, p_qdd_p_qd, p_qdd_p_tau]; % or each element transposed
            pF_d_py(n+1 : 2 * n, :) = Z;
            

            p1 = (pF_d_py.') * obj.G * F_d;
            % p1 = p2.';
            % p2 = (F_d.') * self.G * pF_d_py;
            % p2 = p2.';
            p3 = -2 * (pF_d_py.') * obj.G * y_dot;
            pL_py = 2*p1 + p3;
        end

        % method implemented while validate M(.) and N(.)
        function [Z, F_d] = get_Z_F_d(obj, M, C, dM_dq, dC_dx, n, m, B, qd, u, g_value)
            % m here is the dimensionality of the control signal

            % based on get_pL_py_ein
            pF_d_py = zeros(2*n + m, 2*n+m);
            pF_d_py(1 : n, n + 1 : 2 * n) = eye(n);
        
            % Block Z
            dC_dy = zeros(n, 2*n + m);
            
            dC_dy(:, 1 : 2*n) = dC_dx;
            Minv = inv(M);
        
            % Z_2
        
            % z2_2
            z2_2 = Minv * dC_dy;
        
            % z2_1
            pMinv_pq = einsum(-Minv, einsum(dM_dq, Minv, 'ijk,jl->ilk'), 'li,ijk->ljk');
            pMinv_py = zeros(n, n, 2*n+m);
            pMinv_py(:, :, 1 : n) = pMinv_pq;
            z2_1 = einsum(pMinv_py, C, 'ijk,il->jkl');
        
            % z2    
            z2 = z2_1 + z2_2;
        
            % Z_1
            z1_1 = einsum(pMinv_py, B*u, 'ijk,il->jkl');
        
            pu_py = zeros(m, 2*n + m);
            pu_py(:, 2*n+1: 2*n +m) = eye(m);
            % z1_2 = M \ (B * pu_py);
            z1_2 = Minv * (B * pu_py);
            
        
            % Z
            z1 = z1_1 + z1_2;
            Z = z1 - z2;
        
            % now the other components to obtain pL_py, L the lagrangian
            F_d = zeros(2*n + m, 1);
            F_d(1 : n) = qd;
            F_d(n+1 : 2 * n) = Minv * (B*u - C - g_value);
        end


        function pL_py = get_pL_py_ein(obj, M, C, dM_dq, dC_dx, n, m, B, qd, qdd, u, ud, G, y_dot)
            % same as get_pL_py but using einstein summation
        
            pF_d_py = zeros(2*n + m, 2*n+m);
            pF_d_py(1 : n, n + 1 : 2 * n) = eye(n);
        
            % Block Z
            dC_dy = zeros(n, 2*n + m);
            
            dC_dy(:, 1 : 2*n) = dC_dx;
            Minv = inv(M);
        
            % Z_2
        
            % z2_2
            z2_2 = Minv * dC_dy;
        
            % z2_1
            pMinv_pq = einsum(-Minv, einsum(dM_dq, Minv, 'ijk,jl->ilk'), 'li,ijk->ljk');
            pMinv_py = zeros(n, n, 2*n+m);
            pMinv_py(:, :, 1 : n) = pMinv_pq;
            z2_1 = einsum(pMinv_py, C, 'ijk,il->jkl');
        
            % z2    
            z2 = z2_1 + z2_2;
        
            % Z_1
            z1_1 = einsum(pMinv_py, B*u, 'ijk,il->jkl');
        
            pu_py = zeros(m, 2*n + m);
            pu_py(:, 2*n+1: 2*n +m) = eye(m);
            % z1_2 = M \ (B * pu_py);
            z1_2 = Minv * (B * pu_py);
            
        
            % Z
            z1 = z1_1 + z1_2;
            Z = z1 - z2;
            pF_d_py(n+1 : 2 * n, :) = Z;
        
            % now the other components to obtain pL_py, L the lagrangian
            F_d = zeros(2*n + m, 1);
            F_d(1 : n) = qd;
            F_d(n+1 : 2 * n) = Minv * (B*u - C);
            % F_d(n+1 : 2 * n) = M \ (B*u - C);
            
            % y_dot = [qd; qdd; ud];
            p1 = (pF_d_py.') * G * F_d;
            p2 = (F_d.') * G * pF_d_py;
            p2 = p2.';
            p3 = -2 * (pF_d_py.') * G * y_dot;
            
            % alternative way to compute p1, after simplifying k by hand
            % k = G(1, 1);
            % G_fl = inv(G) .* k;
            % G_full = diag(ones(2*n+m, 1) * k);
            % alt_p1 = zeros(2*n+m, 1);
            % pF_d_py_transp = pF_d_py';
            % for ii = 1 : 2 * n 
                % alt_p1 = alt_p1 +  F_d(ii) * G_fl * pF_d_py_transp(:, ii);
                % alt_p1 = alt_p1 +  F_d(ii) * G_full * pF_d_py_transp(:, ii);
            % alt_p1 = k * pF_d_py_transp(:, 1 : 2*n) * F_d(1 : 2 * n);

            % end
            % alt_p1(1 : 2 *n) = alt_p1(1 : 2 *n) * k;
            % p1
            % alt_p1

            pL_py = p1 + p2 + p3; % check why p2 is requiring a transpose  
        end


    end
end