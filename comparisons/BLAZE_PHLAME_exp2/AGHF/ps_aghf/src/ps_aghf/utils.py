import numbers
import numpy as np
import os
import pickle
import base64
import zlib
import ipdb
import csv
import hashlib

CUSTOM_ALPHABET = b'ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-_'
BASE64_TRANSLATION = bytes.maketrans(b'ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/',
                                     CUSTOM_ALPHABET)

def is_scalar(value):
    return isinstance(value, numbers.Number)

def apply_func_to_vector(func, values):
    """
    Applies a given function to each element of a vector and returns the results as a matrix.

    Args:
        - func (Callable): The function to apply to each element of the vector.
        - values (np.ndarray): A 1-dimensional array of values (n,).

    Returns:
        - np.ndarray: A 2-dimensional array where each row corresponds to the result of applying the function to an element of the input vector.
    """
    temp_res = func(values[0])
    
    if is_scalar(temp_res):
        n_cols = 1
    else:
        n_cols = len(temp_res)

    matrix = np.zeros((len(values), n_cols))
    for ii in range(len(values)):
        matrix[ii, :] = np.squeeze(func(values[ii]))
    return matrix

def save_to_pickle(data, file_path):
    """
    Save data to a pickle file at the specified file path.

    Args:
        - data: The data to be saved.
        - file_path (str): The file path where the pickle file will be saved.
    """
    with open(file_path, 'wb') as file:
        pickle.dump(data, file)

def load_from_pickle(file_path):
    """
    Load data from a pickle file located at the specified file path.

    Args:
        - file_path (str): The file path of the pickle file to load.

    Returns:
        - The data loaded from the pickle file.
    """
    with open(file_path, 'rb') as file:
        data = pickle.load(file)
    return data

def interpolate_matrix(matrix, times, query_times):
    """
    Interpolate a matrix of values over time.

    Args:
        - matrix (numpy.ndarray): Matrix of values with dimensions (N_values, N_dimension).
        - times (numpy.ndarray): Time vector corresponding to the rows of the matrix.
        - query_times (numpy.ndarray): Times at which interpolation is required.

    Returns:
        - numpy.ndarray: Interpolated values at the specified query times with dimensions (len(query_times), N_values).
    """

    # Check if the input matrix and times have compatible dimensions
    if matrix.shape[0] != len(times):
        raise ValueError("The number of rows in the matrix must be equal to the length of the times vector.")
    
    if np.all(np.diff(times) < 0):
        raise ValueError("`times` HAS to be monotonically increasing. Read np.interp documentation")


    # Initialize an empty array to store the interpolated values
    interpolated_values = np.zeros((len(query_times), matrix.shape[1]))

    # Perform interpolation for each dimension separately
    for i in range(matrix.shape[1]):
        # Create an interpolation function for the i-th dimension
        # interpolator = interp1d(times, matrix[:, i], kind='linear', fill_value="extrapolate")

        # Interpolate values at the specified query times for the i-th dimension
        # interpolated_values[:, i] = interpolator(query_times)
        interpolated_values[:, i] = np.interp(query_times, times, matrix[:, i])

    return interpolated_values

def cleanup_folder(fp_folder_store):
    """
    Cleanup the contents of a folder or create it if it doesn't exist.

    Args:
        - fp_folder_store (str): The absolute path of the folder to be cleaned up or created.

    Returns:
        None
    """
    if os.path.exists(fp_folder_store):
        # If folder exists, delete its contents
        for root, dirs, files in os.walk(fp_folder_store):
            for file in files:
                os.remove(os.path.join(root, file))
            for dir in dirs:
                os.rmdir(os.path.join(root, dir))
    else:
        # If folder does not exist, create it
        os.makedirs(fp_folder_store)
        
def check_and_create_folder(fp_folder_store):
    """
   Create a folder if it doesn't exist.

    Args:
        - fp_folder_store (str): The absolute path of the folder to be created.

    Returns:
        None
    """
    if not os.path.exists(fp_folder_store):
        os.makedirs(fp_folder_store)

def generate_random_float(min_val: float, max_val: float) -> float:
    """
    Generate a random float number between min_val and max_val.

    Args:
        - min_val (float): The minimum value of the range.
        - max_val (float): The maximum value of the range.

    Returns:
        - float: A random float number sampled from a uniform distribution
                between min_val and max_val.
    """
    return np.random.uniform(min_val, max_val)

def extract_substring_after(main_string, substring):
    """
    Extracts the part of the main string that comes after the specified substring.

    Args:
        - main_string (str): The main string from which to extract the substring.
        - substring (str): The substring after which the extraction should occur.

    Returns:
        - str or None: The part of the main string after the substring, or None if the substring is not found.
    """
    # Find the position of the substring in the main string
    pos = main_string.find(substring)
    
    # Check if the substring is found
    if pos != -1:
        # Return the part of the string after the substring
        return main_string[pos + len(substring):]
    else:
        # Handle the case when the substring is not found
        return None

def encode_name(input_str):
    """
    Creates a compact encoded version of the string, decodable with `decode_name`.
    Ensures the encoded string is at most 100 characters.
    """
    # Compress the input string
    compressed = zlib.compress(input_str.encode('utf-8'))
    
    # Encode using Base64 and translate to the custom alphabet
    encoded = base64.b64encode(compressed).translate(BASE64_TRANSLATION).decode('utf-8')
    
    # Strip padding for additional space savings
    encoded = encoded.rstrip('=')
    
    # Ensure the result is within the 100-character limit
    ipdb.set_trace()
    # if len(encoded) > 100:
        # raise ValueError("Encoded string exceeds the 100-character limit.")
    
    return encoded

def decode_name(encoded_str):
    """
    Decodes a string created by `encode_name` to recover the original input string.
    """
    # Restore padding if removed
    padding = '=' * (-len(encoded_str) % 4)
    encoded_str = (encoded_str + padding).encode('utf-8')
    
    # Translate back to standard Base64
    standard_encoded = encoded_str.translate(bytes.maketrans(CUSTOM_ALPHABET, b'ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/'))
    
    # Decode and decompress
    compressed = base64.b64decode(standard_encoded)
    return zlib.decompress(compressed).decode('utf-8')

def load_csv_obs_scenario(fp_scene):
    """
    Load a CSV file containing the scene information for a scenario.
    Currently assumes obstacles are axis aligned cuboids with no rotations.

    The CSV file should have the following structure:
    - The first line contains the starting configuration (qstart).
    - The second line contains the goal configuration (qgoal).
    - Subsequent lines contain obstacle information, where each line represents an cuboid obstacle with its center coordinates (x, y, z) and dimensions (width, height, depth) and ends with a NaN.
    
    Args:
        - fp_scene (str): File path to the CSV file containing the scene information.

    Returns:
        - qstart (np.ndarray): Starting configuration as a NumPy array.
        - qgoal (np.ndarray): Goal configuration as a NumPy array.
        - obstacle_centers (list of list of float): List of obstacle center coordinates.
        - obstacle_dimensions (list of list of float): List of obstacle dimensions.
        - obstacle_rotations (list of list of float): List of obstacle rotations (roll, pitch. yaw). Currently assumes no rotations.
        - n_obs (int): Number of obstacles.
    """
    obstacle_centers = []
    obstacle_dimensions = []
    obstacle_rotations = []
    with open(fp_scene, mode ='r') as file:   
        csvFile = csv.reader(file)
        line_number = 0
        for line in csvFile:
            # Check if all entries in the line are 'NaN'
            all_nan = all(num.lower() == 'nan' for num in line)
                
            if line_number == 0:
                qstart = np.array([float(num) for num in line if num != 'NaN'])
            elif line_number == 1:
                qgoal = np.array([float(num) for num in line])
            elif line_number > 2:
                if not all_nan:
                    obstacle_centers.append([float(num) for num in line][:3])
                    obstacle_dimensions.append([float(num) for num in line][3:6])
                    obstacle_rotations.append([0, 0, 0])
            line_number += 1
            
    n_obs = len(obstacle_centers)
    return qstart, qgoal, obstacle_centers, obstacle_dimensions, obstacle_rotations, n_obs
    
def get_semi_unique_identifier(instance):
    """
    Generate a unique identifier based on specific attributes of a ParameterSetActivated instance.

    Args:
        - instance: An instance of ParameterSetActivated

    Returns:
        - str: A unique identifier
    """

    # Extract relevant attributes
    params = [
        instance.s_max, instance.k, instance.abs_tol, instance.rel_tol, 
        instance.p, instance.N, 
        instance.X0.flatten().tolist(), instance.Xf.flatten().tolist(),
        instance.scenario_name, 
        instance.c_cons_obs, instance.k_cons_obs, 
        instance.c_cons_state, instance.k_cons_state, 
        instance.c_cons_input, instance.k_cons_input, 
        instance.k_cons_box, instance.c_cons_box
    ]

    # Convert everything to a string representation
    params_str = str(params)

    # Generate a hash value
    unique_id = hashlib.md5(params_str.encode()).hexdigest()

    return unique_id