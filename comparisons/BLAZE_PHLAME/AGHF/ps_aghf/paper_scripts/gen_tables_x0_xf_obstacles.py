import os
from scipy.io import loadmat
import numpy as np
import pandas as pd
import ipdb


# Generates tables with x0, xf, obstacles( if they exist) for
# Scalability plot:
#   pendulum 1-5 swingup
#       repos/AGHF/AGHF_comparisons/pendulum_saved_worlds
#       scenario_pendulum_swingup_n_links=1.mat
#   kinova: scenario_22_no_obs
#   digit: scenario_step
# Kinova no obstacles:
    # fp_folder_scenarios = os.path.abspath( os.path.join( os.getcwd(), "..", "AGHF_comparisons/kinova_saved_random_worlds" ) )
    # scenario_names = [
    #     'scenario_12_no_obs', 
    #     'scenario_22_no_obs', 
    #     'scenario_48_no_obs',
    #     'scenario_65_no_obs', 
    #     'scenario_13_no_obs',
    #     'scenario_19_no_obs', 
    #     'scenario_29_no_obs', 
    #     'scenario_56_no_obs',
    #     'scenario_75_no_obs', 
    #     'scenario_26_no_obs',
    # ]
# Digit no obstacles:
    # fp_folder_scenarios = os.path.abspath( os.path.join( os.getcwd(), "..", "AGHF_comparisons/digit_saved_pre_scenarios_and_scenarios" ) )
    # scenario_names = [
    #     "scenario_stretch",
    #     "scenario_step",
    # ]

# Kinova obstacles
    # fp_folder_scenarios = os.path.abspath( os.path.join( os.getcwd(), "..", "AGHF_comparisons/kinova_hard_obstacles" ) )
    # scenario_names = [f"test_easy_{num}" for num in range(1, 11)]
    
# Digit obstacles
# fp_folder_scenarios = os.path.abspath( os.path.join( os.getcwd(), "..", "AGHF_comparisons/digit_saved_pre_scenarios_and_scenarios" ) )

# scenario_names = [
#     "scenario_2",
#     "scenario_4",
#     "scenario_6",
#     "scenario_8",
# ]

# One big table for q0, qf, qd0, qdf
# One table for obstacles


def df_to_latex_table(df: pd.DataFrame, filepath: str, precision: int = 3) -> None:
    """
    Convert a DataFrame with specific columns ('scenario_name', 'x0', 'xf', 'obstacles') 
    into a LaTeX table and save it to a file.

    Parameters:
    - df (pd.DataFrame): DataFrame containing 'scenario_name' (str), 'x0' (np.array), 
      'xf' (np.array), and 'obstacles' (np.array of shape (n, 4)) columns.
    - filepath (str): Path to save the LaTeX table file.
    - precision (int): Number of significant digits to use in the LaTeX table.
    """
    # Open the file to write LaTeX table content
    with open(filepath, 'w') as file:
        # Write the LaTeX table headers
        file.write(r"\begin{table}[h]\n")
        file.write(r"\centering\n")
        file.write(r"\begin{tabular}{|l|c|c|c|}\n")
        file.write(r"\hline\n")
        file.write(r"Scenario Name & $x_0$ & $x_f$ & Obstacles \\ \hline\n")

        # Iterate over each row in the DataFrame
        for _, row in df.iterrows():
            # Format 'x0' and 'xf' as LaTeX vectors
            ipdb.set_trace()
            x0_latex = ' '.join(f"{x:.{precision}g}" for x in row['x0'])
            x0_latex = r"$\begin{bmatrix}" + x0_latex + r"\end{bmatrix}$"

            xf_latex = ' '.join(f"{x:.{precision}g}" for x in row['xf'])
            xf_latex = r"$\begin{bmatrix}" + xf_latex + r"\end{bmatrix}$"

            # Format 'obstacles' as a LaTeX matrix
            obstacles_latex = r"\begin{bmatrix}"
            for obs in row['obstacles']:
                obstacles_latex += " & ".join(f"{o:.{precision}g}" for o in obs) + r" \\ "
            obstacles_latex = obstacles_latex.rstrip(" \\ ") + r"\end{bmatrix}$"

            # Write row to LaTeX file
            file.write(f"{row['scenario_name']} & {x0_latex} & {xf_latex} & ${obstacles_latex} \\\\ \n")
            file.write(r"\hline\n")

        # Close the table in LaTeX
        file.write(r"\end{tabular}\n")
        file.write(r"\end{table}\n")
        

def gen_table_x0_xf(fp_scenarios, l_scenario_names, fp_latex, precision):
    # l_fp_scenarios is a list of scenarios
    # l_scenario_names is a list of list
    # l_fp_scenarios[ii] is the fp for all scenario_names l_scenario_names[ii]
    
    vec_x0 = []
    vec_xf = []
    vec_scenario_name = []
    vec_obstacles = []
    # vec_obs_pos = []
    # vec_obs_r = []
    
    for ii, fp_scenario in enumerate(fp_scenarios):
        scenario_names = l_scenario_names[ii]
        for jj, scenario_name in enumerate(scenario_names):
            curr_fp_scenario = os.path.join(fp_scenario, scenario_name)
            data_scenario = loadmat(curr_fp_scenario)
            q_traj = data_scenario['q_traj'].astype(dtype=np.double, order='F')
            q_start = q_traj[0, :].reshape(-1, 1)
            q_end = q_traj[-1, :].reshape(-1, 1)
            qd_start = data_scenario['qd_start'].astype(dtype=np.double, order='F').reshape(-1, 1)
            qd_end = data_scenario['qd_end'].astype(dtype=np.double, order='F').reshape(-1, 1)

            x0 = np.concatenate( ( q_start, qd_start ) ).astype(dtype=np.double, order='F')
            xf = np.concatenate( ( q_end, qd_end ) ).astype(dtype=np.double, order='F')
            
            if "obs_mat_values" in data_scenario:
                vec_obstacles.append(data_scenario['obs_mat_values'].T)
            else:
                vec_obstacles.append(None)
            
            vec_x0.append(x0)
            vec_xf.append(xf)
            vec_scenario_name.append(scenario_name)
    
    df = pd.DataFrame(data={"scenario_name": vec_scenario_name, 
                            "x0": vec_x0, "xf": vec_xf, 
                            "obstacles": vec_obstacles})
    
    df_to_latex_table(df, fp_latex, precision)

fp_scenarios = [
    os.path.abspath( os.path.join( os.getcwd(), "..", "AGHF_comparisons/pendulum_saved_worlds")),
    os.path.abspath( os.path.join( os.getcwd(), "..", "AGHF_comparisons/kinova_saved_random_worlds" ) ),
    os.path.abspath( os.path.join( os.getcwd(), "..", "AGHF_comparisons/digit_saved_pre_scenarios_and_scenarios" ) ),
    os.path.abspath( os.path.join( os.getcwd(), "..", "AGHF_comparisons/kinova_hard_obstacles" ) ),
    os.path.abspath( os.path.join( os.getcwd(), "..", "AGHF_comparisons/digit_saved_pre_scenarios_and_scenarios" ) ),
]

l_scenario_names = [
    [f"scenario_pendulum_swingup_n_links={ii}" for ii in range(1, 6)],
    [
        'scenario_12_no_obs', 
        'scenario_22_no_obs', 
        'scenario_48_no_obs',
        'scenario_65_no_obs', 
        'scenario_13_no_obs',
        'scenario_19_no_obs', 
        'scenario_29_no_obs', 
        'scenario_56_no_obs',
        'scenario_75_no_obs', 
        'scenario_26_no_obs',
    ],
    [
        "scenario_stretch",
        "scenario_step",
    ],
    [f"test_easy_{num}" for num in range(1, 11)],
    [
    "scenario_2",
    "scenario_4",
    "scenario_6",
    "scenario_8",
    ]
]

gen_table_x0_xf(fp_scenarios, l_scenario_names, "paper_scripts/text.tex", 3)
