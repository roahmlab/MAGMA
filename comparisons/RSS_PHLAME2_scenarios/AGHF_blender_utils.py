from scipy.io import loadmat

def load_blender_scenario(fp_mat):
    """
    Loads a .mat file formatted to be used in Blender.

    The .mat file should contain the following variables:
    - q_traj: Forward trajectory matrix of shape (num_times, nq).
    - q_traj_ini: Initial guess trajectory matrix of shape (num_times, nq).
    - t: Time vector of shape (num_times, 1).
    - obs_mat: Obstacle matrix of shape (num_obs, 4), where each row is [x, y, z, radius].
    - q_start: Starting configuration of shape (1, nq).
    - q_goal: Goal configuration of shape (1, nq).

    Args:
        - fp_mat (str): File path to the .mat file containing the scenario.

    Returns:
        - t (np.ndarray): Time vector of shape (num_times, 1).
        - q_traj (np.ndarray): Forward trajectory matrix of shape (num_times, nq).
        - q_traj_ini (np.ndarray): Initial guess trajectory matrix of shape (num_times, nq).
        - obs_mat (np.ndarray): Obstacle matrix of shape (num_obs, 4).
        - q_start (np.ndarray): Starting configuration of shape (nq, 1).
        - q_goal (np.ndarray): Goal configuration of shape (nq, 1).
    """
    data_scenario = loadmat(fp_mat)
    q_traj = data_scenario['q_traj_fwd']
    q_traj_ini = data_scenario['q_traj_ini_guess']
    t = data_scenario['solution_t']
    obs_mat = data_scenario['obs_mat']
    q_start = data_scenario['q_start']
    q_goal = data_scenario['q_goal']
    
    return t, q_traj, q_traj_ini, obs_mat, q_start, q_goal