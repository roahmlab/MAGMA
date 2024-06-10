
import numpy as np
import ipdb
import pickle
from scipy.io import savemat


# move to common utils
def apply_func_to_vector(func, values):
    temp_res = func(values[0])
    n_cols = len(temp_res)
    matrix = np.zeros((len(values), n_cols))
    for ii in range(len(values)):
        # ipdb.set_trace()
        matrix[ii, :] = np.squeeze(func(values[ii]))
    return matrix

def save_to_pickle(data, file_path):
    """
    Save data to a pickle file at the specified file path.

    Args:
        data: The data to be saved.
        file_path (str): The file path where the pickle file will be saved.
    """
    with open(file_path, 'wb') as file:
        pickle.dump(data, file)

def load_from_pickle(file_path):
    """
    Load data from a pickle file located at the specified file path.

    Args:
        file_path (str): The file path of the pickle file to load.

    Returns:
        The data loaded from the pickle file.
    """
    with open(file_path, 'rb') as file:
        data = pickle.load(file)
    return data

# code to analyze a scenario
def analyze_scenario_result(fp_scenario):
    all_results = load_from_pickle(fp_scenario)
    data = all_results[0]
    # dict_parameters = {
    # 'x0': x0,
    # 'xf': xf,
    # 'weight_x': weight_x,
    # 'weight_u': weight_u,
    # 'weight_xf': weight_xf,
    # 'robot_name': robot_name,
    # 'dt': dt,
    # 'N': N,
    # 'X': X,
    # 'U': U,
    # 't_solve': t_solve,
    # 'cost_helper': cost_helper,
    # }

    # savemat("croco_kinova_no_obs_world_58.mat", data)
    # ipdb.set_trace()

    dt = data['dt']
    x0 = data['x0']
    xf = data['xf']
    U = data['U'] # (num_times, NB)
    U = U.T # (NB, num_times)
    X = data['X']
    
    U_norm = np.sum(U * U, axis=0)
    avg_control = dt * np.sum(U_norm)

    ipdb.set_trace()
