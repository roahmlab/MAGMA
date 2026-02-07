
import numpy as np
import ipdb
import pickle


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