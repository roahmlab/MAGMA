# Loads the sequential results produced by aghf, croco and aligator.
# Creates barplots
import os
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
import ipdb

from .common_comparison import get_all_scenario_names
from .common_comparison import group_results

   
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
        
def annotate_bars(ax, bars, values, color, unit):
    # Calculate the middle of the plot in the y-axis
    y_middle = (ax.get_ylim()[0] + ax.get_ylim()[1]) / 2

    for bar, value in zip(bars, values):
        x = bar.get_x() + bar.get_width() / 2
        if value == 0:
            text = "Unsuccessful"
            y = y_middle  # Use the middle of the y-axis
        else:
            text = f'{value:.2f} {unit}'
            y = bar.get_height()

        ax.text(
            x,
            y,
            text,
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

def prepare_plot_data(res_aghf, res_croco, res_alig, force_methods=[], plot_type="solve_time"):
    """
    Prepare data for plotting.
    
    Inputs:
    -------
    res_aghf, res_croco, res_alig: Dictionaries containing results for AGHF, Crocoddyl, and Aligator methods.
    force_methods: List of methods to force into the plot even if they have no data.
    plot_type: "solve_time" or "u2" - determines which data to extract.
    
    Returns:
    --------
    methods, values, colors: Lists of methods, corresponding values, and colors for the plot.
    """
    methods = []
    values = []
    colors = []

    if res_aghf is not None:
        methods.append('AGHF')
        # values.append(res_aghf['avg_u2'])
        values.append(res_aghf['avg_t_solve'] if plot_type == "solve_time" else res_aghf['avg_u2'])
        colors.append('#1C7709')  # AGHF color

    if res_croco is not None:
        methods.append('Crocoddyl')
        values.append(res_croco['avg_t_solve'] if plot_type == "solve_time" else res_croco['avg_u2'])
        colors.append('#FFA719')  # Crocoddyl color
    elif 'Crocoddyl' in force_methods:
        methods.append('Crocoddyl')
        values.append(0)
        colors.append('#FFA719')  # Crocoddyl color
    
    if res_alig is not None:
        methods.append('Aligator')
        values.append(res_alig['avg_t_solve'] if plot_type == "solve_time" else res_alig['avg_u2'])
        colors.append('#D3168A')  # Aligator color
    elif 'Aligator' in force_methods:
        methods.append('Aligator')
        values.append(0.0)
        colors.append('#D3168A')  # Aligator color
    
    return methods, values, colors

def plot_bar_chart(methods, values, colors, y_label, fp_figure, title, font_size, log_scale=False, annotate_unit=""):
    """
    General function to create and save a bar plot.
    
    Inputs:
    -------
    methods, values, colors: Lists of method names, values, and colors.
    y_label: Label for the y-axis.
    fp_figure: File path to save the figure.
    title: Title of the plot.
    font_size: Font size for the plot text.
    log_scale: Boolean indicating if a logarithmic scale should be used.
    annotate_unit: The unit for annotation on the bars.
    """
    fig, ax1 = plt.subplots(figsize=(8, 6))
    x = np.arange(len(methods))  # the label locations
    
    # Plotting the bars
    bars = ax1.bar(x, values, width=0.4, color=colors, log=log_scale)

    # Adding the plot title and labels
    ax1.set_title(title, fontsize=font_size + 2)
    ax1.set_ylabel(y_label, fontsize=font_size, fontfamily='Arial')
    
    # Adding numerical values on top of bars
    annotate_bars(ax1, bars, values, color='red' if "solve time" in y_label.lower() else 'blue', unit=annotate_unit)
    
    # Setting x-ticks and labels
    ax1.set_xticks(x)
    ax1.set_xticklabels(methods, fontfamily='Arial', fontsize=font_size)
    
    # Adding grid lines
    ax1.grid(True, which="both" if log_scale else "major", axis='y', linestyle='--', linewidth=0.5)
    
    # Save and close the plot
    plt.tight_layout()
    plt.savefig(fp_figure, format='pdf')
    plt.close()

def plot_solve_time(res_aghf, res_croco, res_alig, fp_figure, log_scale_time=False, title="Solve Time Comparison", font_size=12, force_methods=[]):
    """
    Refactored function to plot solve times using the generalized plot_bar_chart function.
    """
    methods, solve_times, colors = prepare_plot_data(res_aghf, res_croco, res_alig, force_methods, plot_type="solve_time")
    solve_times_converted, time_unit = convert_time_units(solve_times)
    y_label = f'Solve time ({time_unit})'
    
    plot_bar_chart(methods, solve_times_converted, colors, y_label, fp_figure, title, font_size, log_scale_time, annotate_unit=time_unit)

def plot_u2(res_aghf, res_croco, res_alig, fp_figure, log_scale_u2=True, title="u^2 Comparison", font_size=12, force_methods=[]):
    """
    Refactored function to plot u^2 values using the generalized plot_bar_chart function.
    """
    methods, u2_values, colors = prepare_plot_data(res_aghf, res_croco, res_alig, force_methods, plot_type="u2")
    y_label = r'$\int || u(t) ||^2 \, dt$'
    
    plot_bar_chart(methods, u2_values, colors, y_label, fp_figure, title, font_size, log_scale_u2, annotate_unit="")
    
    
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

    if "no_obs" in scenario_name:
        plot_u2(res_aghf, res_croco, res_alig, fp_figure_u2, log_scale_u2=True, title="", 
                font_size=14, force_methods=['AGHF', 'Crocoddyl'])
        plot_solve_time(res_aghf, res_croco, res_alig, fp_figure_t_solve, 
                        log_scale_time=True, title="", font_size=14, force_methods=['AGHF', 'Crocoddyl'])
    else:
        plot_u2(res_aghf, res_croco, res_alig, fp_figure_u2, log_scale_u2=True, title="", 
                font_size=14, force_methods=['AGHF', 'Crocoddyl', 'Aligator'])
        plot_solve_time(res_aghf, res_croco, res_alig, fp_figure_t_solve, 
                        log_scale_time=True, title="", font_size=14, force_methods=['AGHF', 'Crocoddyl', 'Aligator'])