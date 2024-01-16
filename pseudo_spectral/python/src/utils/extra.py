
import numpy as np

def apply_func_to_vector(func, values):
    temp_res = func(values[0])
    n_cols = len(temp_res)
    matrix = np.zeros((len(values), n_cols))
    for ii in range(len(values)):
        matrix[ii, :] = func(values[ii])
    return matrix