# Reorganization



Aghf[Cheb]  # Aghf inherits from Cheb
    (p, N, X0, Xf, k, j_type, fp_urdf)

Aghf[Cheb]  # Aghf inherits from Cheb
    (name, p, s_max, k, abs_tol, rel_tol, method_name, max_steps, ns_points,
     N, j_type, fp_urdf, X0, Xf, ps_values_ini, cheb_t, D, D2, s_span)

    -> has a function that genereates an instance of ParameterSetBase

Cheb
    # passed in the constructor
    (p, N, X0, Xf) 
    # computed when the class is instantiated
    (cheb_t, D, D2) 
    # member functions
    def cheb_diff(cheb_t, p)
    def cheb_interp(Xi_col)
    def get_chebnodes_Ds(p)
    def get_q_func_q_mat(t, p)
    def generate_line_ic()
    generate_ic_from_q_traj()

ParameterSetBase[Cheb]
    ## we inherit from Cheb to use the function to generate initial trajectories
    : fully describes a single run of the AGHF method
    (name, p, s_max, k, abs_tol, rel_tol, method_name, max_steps, ns_points,
     N, j_type, fp_urdf, X0, Xf, ps_values_ini, cheb_t, D, D2, s_span)
    # member functions
    update_aps_line()

ParameterSetWorld[ParameterSetBase] # ParameterSetWorld inherits from ParameterSetBase
    : fully describes a single run of the AGHF method from a mat file that contains armour trajectories in the format BZ decided upon
    (fp_world, fp_trail)
    (data_world, data_trail, obstacles, num_obstacles, obs_tau)
    # member functions
    load_data_mat
    update_bcs_from_mat: update X0, Xf from armour trail trajectory
    update_aps_from_trail: interpolates to update ps_values_ini
    extract_obstacles
    update_obstacles

Aghf[Cheb]
    ## We are only inheriting from cheb to use q_func, cheb_t
    # passed in the constructor
    (ParameterSetBase instance_psb) 
    : in this version the aghf class is constructed using `instance_psb`
    # Member functions 
    rhs_pde_pino_cpp()
    integrand_act_pino()
    right_hand_side_scikits() # this is just a wrapper to make things easier when interfacing
    update_L() # will be updated by a C++ function soon...
    -- Control extraction stuff!

ResultBase[ParameterSetBase]
    # args passed to the constructor
    (sol, t_solve, timeout, type_result:[SUCESS, TIMEOUT, CVODE_ERROR, OTHER], other stuff required by ParameterSetBase)
    # member functions
    generate_uniquename() : to ease the storing of pickles

Experiment
    (ParameterSetBase `parameter_sets`, created_at, timeout, rhs_extra_args, set_obstacles, folder_store)
    When running a single experiment:
        1. Instantiates AGHF from a `instance_psb`
        2. Runs odeint
        3. Generates an instance of `ResultBase`

--------------------------------------------------

PostAghf[Aghf]
    (ResultBase result_instance)
    or
    (sol, t_solve, timeout, type_result)
    function to generate ||u^2|| along s_span
    function to generate ||u^2|| ini
    function to generate ||u^2|| end
    function to extract controls?(maybe move it to Aghf)
    function to forward simulate
    other functions to compute stuff based on a solution

PostProcess
    ## Should be able to generate .csv, plots based on ResultBase
    (fp_folder_store)
    ## To generate a table of data:
    """
    For each pickle:
        pickled ResultBase -> ResultBase -> PostAghf ----> compute row data
    """