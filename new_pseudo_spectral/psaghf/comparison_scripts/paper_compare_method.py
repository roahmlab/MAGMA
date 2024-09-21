# Loads the sequential results produced by aghf, croco and aligator.
# Creates barplots
import os
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
import ipdb

def get_all_scenario_names(fp_params, list_fn_params):
    all_scenario_names = []
    for fn_params in list_fn_params:
        fp_param = os.path.join(fp_params, fn_params)
        data_aghf = pd.read_pickle(fp_param)['aghf']
        for N, param_dict in data_aghf:
            scenario_name = param_dict['scenario_name']
            all_scenario_names.append(scenario_name)
    
    return all_scenario_names
            

def group_results(scenario_name, fp_storage, folders_list):
    # handle the case where the folder doesn't exist: either we didn't run the 
    # experiment or not successful result was obtained.
    # get all folders that correspond to the scenario
    # open csvs and merge
    # get avg t_solve, u2 fwd
    # return dict with keys avg_t_solve, avg_u2, scenario_name, method_name
    
    folders_exp = list( filter( lambda folder_name: f"{scenario_name}_n_repeat" in folder_name, folders_list))
    
    t_solve_vec = np.zeros(10)
    u2_vec = np.zeros(10)
    solver_name = None
        
    if len(folders_exp) > 0:
        for ii, folder in enumerate(folders_exp):
            fp_folder = os.path.join( fp_storage, folder )
            if "csv" in folder:
                # aghf folder
                # ipdb.set_trace()
                fn_csv = [ f for f in os.listdir(fp_folder) if "fwd_success" in f][0]
                fp_csv = os.path.join(fp_folder, fn_csv)
                df = pd.read_csv(fp_csv)
                t_solve_vec[ii] = float(df['t_solve'].iloc[0])
                u2_vec[ii] = float(df['best_u_sq_real'].iloc[0])
                solver_name = "aghf"
            else:
                # aligator or croco
                fn_csv = [f for f in os.listdir(fp_folder) if "csv" in f][0]
                if "croco" in fn_csv:
                    solver_name = "croco"
                elif "alig" in fn_csv:
                    solver_name = "alig"
                else:
                    raise("Only expected aligator or crocoddyl")
                
                fp_csv = os.path.join(fp_folder, fn_csv)
                df = pd.read_csv(fp_csv)
                t_solve_vec[ii] = float(df['t_solve'].iloc[0])
                u2_vec[ii] = float( df['u_sq_real'].iloc[0][2:-2] )

        res_dict = {"avg_t_solve": np.mean(t_solve_vec),
                    "avg_u2": np.mean(u2_vec),
                    "scenario_name": scenario_name,
                    "method_name": solver_name}
        return res_dict
    else:
        return None
    
def plot_common_setup(methods, colors, title, fp_figure):
    """
    Common setup for both bar plots.
    This function sets up the figure and axes.
    
    Inputs:
    -------
    methods: List of method names (e.g., ['AGHF', 'Crocoddyl', 'Aligator']).
    colors: List of corresponding colors.
    title: The title of the plot.
    fp_figure: The file path to save the PDF.
    
    Returns:
    --------
    fig, ax1: The figure and axis object for plotting.
    x: The positions of the bars on the x-axis.
    """
    x = np.arange(len(methods))  # the label locations
    
    # Create a figure and axis
    fig, ax1 = plt.subplots(figsize=(10, 6))
    ax1.set_xticks(x)
    
    # Set the title for the plot
    ax1.set_title(title)
    
    return fig, ax1, x

# def annotate_bars(ax, bars, values, color):
#     """
#     Annotates the bars with their respective values on top.
    
#     Inputs:
#     -------
#     ax: The axis object.
#     bars: The bar container object.
#     values: The list of values to annotate.
#     color: The color of the annotations.
#     """
#     for bar, value in zip(bars, values):
#         yval = bar.get_height()
#         ax.text(bar.get_x() + bar.get_width()/2, yval, f'{value:.2e}', 
#                 ha='center', va='bottom', color=color, fontfamily='Arial')
        
def annotate_bars(ax, bars, values, color, unit):
    for bar, value in zip(bars, values):
        ax.text(
            bar.get_x() + bar.get_width() / 2,
            bar.get_height(),
            f'{value:.2f} {unit}',
            ha='center',
            va='bottom',
            color=color,
            fontfamily='Arial',
            fontsize=ax.title.get_fontsize()  # Set same as title font size
        )        

# Helper function to choose the best time unit
def convert_time_units(values):
    max_time = max(values)
    if max_time >= 1:  # Values are in seconds
        return values, 's'
    elif max_time >= 1e-3:  # Values are in milliseconds
        return [val * 1e3 for val in values], 'ms'
    elif max_time >= 1e-6:  # Values are in microseconds
        return [val * 1e6 for val in values], 'µs'
    else:  # Values are in nanoseconds
        return [val * 1e9 for val in values], 'ns'


# Plot function for solve time
def plot_solve_time(res_aghf, res_croco, res_alig, fp_figure, log_scale_time=False, title="Solve Time Comparison", font_size=12):
    """
    This function creates a bar plot for solve times.
    
    Inputs:
    -------
    res_aghf, res_croco, res_alig: Dictionaries containing results for AGHF, Crocoddyl, and Aligator methods.
    log_scale_time: Boolean, whether to use a logarithmic scale for solve time.
    title: String, the title of the plot.
    fp_figure: The file path to save the PDF.
    font_size: Integer, the font size for the plot text.
    """
    
    # Prepare data for plotting
    methods = []
    solve_times = []
    colors = []
    
    if res_aghf is not None:
        methods.append('AGHF')
        solve_times.append(res_aghf['avg_t_solve'])
        colors.append('#1C7709')  # AGHF color
    
    if res_croco is not None:
        methods.append('Crocoddyl')
        solve_times.append(res_croco['avg_t_solve'])
        colors.append('#FFA719')  # Crocoddyl color
    
    if res_alig is not None:
        methods.append('Aligator')
        solve_times.append(res_alig['avg_t_solve'])
        colors.append('#D3168A')  # Aligator color
    
    # Convert solve times to the most appropriate unit
    solve_times_converted, time_unit = convert_time_units(solve_times)
    
    # Common plot setup
    fig, ax1 = plt.subplots(figsize=(8, 6))
    x = np.arange(len(methods))  # the label locations
    
    # Set font size for the plot
    plt.rcParams.update({'font.size': font_size})
    
    # Set axis labels and title
    ax1.set_title(title, fontsize=font_size + 2)
    ax1.set_ylabel(f'Solve time ({time_unit})', color='red', fontsize=font_size, fontfamily='Arial')
    
    # Plot solve time values (left y-axis)
    bars_time = ax1.bar(x, solve_times_converted, width=0.4, color=colors, log=log_scale_time)
    
    # Add numerical values on top of solve time bars
    annotate_bars(ax1, bars_time, solve_times_converted, color='red', unit=time_unit)
    
    # Modify x-axis labels to show method names and that it's the solve time plot
    ax1.set_xticks(x)
    ax1.set_xticklabels(methods, fontfamily='Arial', fontsize=font_size)
    
    # Add a grid for the y-axis
    ax1.grid(True, which="both" if log_scale_time else "major", axis='y', linestyle='--', linewidth=0.5)
        
    # Save the plot as a PDF
    plt.tight_layout()
    plt.savefig(fp_figure, format='pdf')
    plt.close()

# Plot function for u^2
def plot_u2(res_aghf, res_croco, res_alig, fp_figure, log_scale_u2=True, title="u^2 Comparison", font_size=12):
    """
    This function creates a bar plot for u^2 values.
    
    Inputs:
    -------
    res_aghf, res_croco, res_alig: Dictionaries containing results for AGHF, Crocoddyl, and Aligator methods.
    log_scale_u2: Boolean, whether to use a logarithmic scale for u^2 values.
    title: String, the title of the plot.
    fp_figure: The file path to save the PDF.
    """
    
    # Prepare data for plotting
    methods = []
    u2_values = []
    colors = []
    
    if res_aghf is not None:
        methods.append('AGHF')
        u2_values.append(res_aghf['avg_u2'])
        colors.append('#1C7709')  # AGHF color
    
    if res_croco is not None:
        methods.append('Crocoddyl')
        u2_values.append(res_croco['avg_u2'])
        colors.append('#FFA719')  # Crocoddyl color
    
    if res_alig is not None:
        methods.append('Aligator')
        u2_values.append(res_alig['avg_u2'])
        colors.append('#D3168A')  # Aligator color
    
    # Common plot setup
    fig, ax1, x = plot_common_setup(methods, colors, title, fp_figure)
    # ax1.set_xlabel('Method')
    ax1.set_ylabel(r'$\int || u(t) ||^2 \, dt$', color='blue', fontsize=font_size)
    
    ipdb.set_trace()
    
    # Plot u^2 values (left y-axis)
    bars_u2 = ax1.bar(x, u2_values, width=0.4, color=colors, log=log_scale_u2)
    
    # Add numerical values on top of u^2 bars
    annotate_bars(ax1, bars_u2, u2_values, color='blue', unit="")
    
    # Modify x-axis labels to show method names and that it's the u^2 plot
    x_labels = [f'{method}' for method in methods]
    ax1.set_xticklabels(x_labels, fontfamily='Arial', fontsize=font_size)
    
    # Add a grid for the u^2 axis if logarithmic scale is used
    ax1.grid(True, which="both" if log_scale_u2 else "major", axis='y', linestyle='--', linewidth=0.5)
    
    # Save the plot as a PDF
    plt.tight_layout()
    plt.savefig(fp_figure, format='pdf')
    plt.close()

list_fn_params = [
    # "pendulum_params_small_gains.pkl",
    # "scenario_name=scenario_13_no_obs_kinova_no_obs_small_gains.pkl",
    # "scenario_name=scenario_13_kinova_obs_small_gains.pkl",

    "scenario_name=scenario_12_no_obs_kinova_no_obs_small_gains.pkl",
    "scenario_name=scenario_22_no_obs_kinova_no_obs_small_gains.pkl",
    "scenario_name=scenario_48_no_obs_kinova_no_obs_small_gains.pkl",
    "scenario_name=scenario_65_no_obs_kinova_no_obs_small_gains.pkl",
    "digit_step_no_obstacles_large_gains.pkl",

    "scenario_name=scenario_12_kinova_obs_small_gains.pkl",
    "scenario_name=scenario_22_kinova_obs_small_gains.pkl",
    "scenario_name=scenario_48_kinova_obs_small_gains.pkl",
    "scenario_name=scenario_65_kinova_obs_small_gains.pkl",
    
    "scenario_name=scenario_2-digit_obstacles_large_gains.pkl",
    "scenario_name=scenario_4-digit_obstacles_large_gains.pkl",
    "scenario_name=scenario_6-digit_obstacles_large_gains.pkl",
    "scenario_name=scenario_8-digit_obstacles_large_gains.pkl",

]

FP_FOLDER_AGHF = "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/timing_scripts/storage"
FP_FOLDER_CROCO = "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/timing_scripts/storage"
FP_FOLDER_ALIG = "/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/timing_scripts/storage"
FP_FOLDER_PARAMS = "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/comparison_scripts/best_parameters/"
FP_FOLDER_STORE = "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/comparison_scripts/barplot_figures"
# unconstrained: pendulums, kinova, digit
# constrained: kinova, digit

folders_aghf = [ f for f in os.listdir(FP_FOLDER_AGHF) if f.endswith("csv") ]
folders_croco = os.listdir(FP_FOLDER_CROCO)
folders_alig = os.listdir(FP_FOLDER_ALIG)

all_scenario_names = get_all_scenario_names(FP_FOLDER_PARAMS, list_fn_params)

for scenario_name in all_scenario_names:
    res_aghf = group_results(scenario_name, FP_FOLDER_AGHF, folders_aghf)
    res_croco = group_results(scenario_name, FP_FOLDER_CROCO, folders_croco)
    res_alig = group_results(scenario_name, FP_FOLDER_ALIG, folders_alig)
    fp_figure_u2 = os.path.join(FP_FOLDER_STORE, f"paper_barplot_u2_scenario={scenario_name}.pdf")
    fp_figure_t_solve = os.path.join(FP_FOLDER_STORE, f"paper_barplot_t_solve_scenario={scenario_name}.pdf")
    # ipdb.set_trace()
    # Generate appropriate titles
                    
    plot_u2(res_aghf, res_croco, res_alig, fp_figure_t_solve, log_scale_u2=True, title="", font_size=14)
    plot_solve_time(res_aghf, res_croco, res_alig, fp_figure_u2, log_scale_time=True, title="", font_size=14)
    # ipdb.set_trace()