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
    
def gen_comparison_by_scenario_name(all_dict_data, fp_figure, value_key, scenario_order, 
                                    method_colors, method_display_names, y_log, force_methods=None, fontsize=14):
    """
    Generates a pdf corresponding to a barplot with a y-axis and specified colors for each method.
    On the x-axis, we have scenario_name in a specified order.
    For each x-tick in the x-axis, we have barplots corresponding to a different method_name.
    On the y-axis, we either have avg_t_solve or avg_u2, depending on value_key.
    
    Input:
    ------
    all_dict_data: List[Dict], each dict has keys
        'avg_t_solve', 'avg_u2', 'scenario_name', 'method_name'
    fp_figure: str: filepath of where to store the vectorized pdf
    value_key: str: either 'avg_u2' or 'avg_t_solve'
    scenario_order: List[Tuple[str, str]]: Each tuple contains 
        (actual_scenario_name, display_scenario_name)
    method_colors: Dict[str, str]: A dictionary specifying the color for each method_name
    method_display_names: Dict[str, str]: A dictionary specifying how to display each method_name in the plot
    y_log: bool: If True, use a logarithmic scale for the y-axis
    force_methods: List[str] (optional): If provided, add these methods even if they don't appear in the data
    fontsize: int (optional): Font size for all text elements in the plot (default is 12)
    """
    # Extract the actual scenario names and display names
    scenarios = [item[0] for item in scenario_order]
    display_names = [item[1] for item in scenario_order]
    
    # Extract unique method names
    methods = sorted(set(item['method_name'] for item in all_dict_data))
    
    # Create a nested dictionary to hold values for each (scenario, method)
    data = {scenario: {method: None for method in methods} for scenario in scenarios}
    
    # Populate the data dictionary
    for entry in all_dict_data:
        scenario = entry['scenario_name']
        method = entry['method_name']
        value = entry[value_key]
        if scenario in data:
            data[scenario][method] = value

    # Convert data dictionary into a DataFrame
    df = pd.DataFrame(data).T  # Transpose to have scenarios as rows and methods as columns
    
    ipdb.set_trace()

    if force_methods is not None:
        for force_method in force_methods:
            if force_method not in df:
                methods += [force_method]
                df[force_method] = 0
        
    # Plotting
    fig, ax = plt.subplots(figsize=(12, 8))

    # Determine positions for the x-ticks
    x = np.arange(len(scenarios))  # the label locations
    width = 0.15  # width of the bars

    # Plot each method as a separate bar set with specified colors and display names
    for i, method in enumerate(methods):
        y_values = df[method].values
        color = method_colors.get(method, 'gray')  # Default to 'gray' if color not specified
        display_name = method_display_names.get(method, method)  # Default to the original name if not specified
        ax.bar(x + i * width, y_values, width, label=display_name, color=color)

    # Set logarithmic scale for y-axis
    if y_log:
        ax.set_yscale('log')
    
    # Add grid lines
    ax.grid(True, which='both', linestyle='--', linewidth=0.5)
    
    # Set y-axis label based on the value_key
    if value_key == 'avg_t_solve':
        ax.set_ylabel('Solve time [s]', fontsize=fontsize)
    elif value_key == 'avg_u2':
        ax.set_ylabel(r'$\int ||u(t)||^2 dt$', fontsize=fontsize)
    
    # Set tick positions and labels for the x-axis
    ax.set_xticks(x + width * (len(methods) - 1) / 2)
    ax.set_xticklabels(display_names, rotation=45, ha="right", fontsize=fontsize)
    ax.legend(title="Methods", fontsize=fontsize, title_fontsize=fontsize)
    
    # Set x-axis label font size
    plt.setp(ax.get_xticklabels(), fontsize=fontsize)
    plt.setp(ax.get_yticklabels(), fontsize=fontsize)

    plt.tight_layout()

    # Save the plot as a PDF
    plt.savefig(fp_figure, format='pdf')
    plt.close()

def gen_table_by_scenario_name(all_dict_data, fp_figure, value_key, scenario_order, 
                               method_display_names, force_methods=None, fontsize=14):
    """
    Generates a pdf corresponding to a table with scenario names as rows and methods as columns.
    The cells of the table contain either avg_t_solve or avg_u2 values depending on value_key.

    Input:
    ------
    all_dict_data: List[Dict], each dict has keys
        'avg_t_solve', 'avg_u2', 'scenario_name', 'method_name'
    fp_figure: str: filepath of where to store the vectorized pdf
    value_key: str: either 'avg_u2' or 'avg_t_solve'
    scenario_order: List[Tuple[str, str]]: Each tuple contains 
        (actual_scenario_name, display_scenario_name)
    method_display_names: Dict[str, str]: A dictionary specifying how to display each method_name in the table
    force_methods: List[str] (optional): If provided, add these methods even if they don't appear in the data
    fontsize: int (optional): Font size for all text elements in the table (default is 14)
    """
    # Extract the actual scenario names and display names
    scenarios = [item[0] for item in scenario_order]
    display_names = [item[1] for item in scenario_order]
    
    # Extract unique method names
    methods = sorted(set(item['method_name'] for item in all_dict_data))
    
    # Create a nested dictionary to hold values for each (scenario, method)
    data = {scenario: {method: None for method in methods} for scenario in scenarios}
    
    # Populate the data dictionary
    for entry in all_dict_data:
        scenario = entry['scenario_name']
        method = entry['method_name']
        value = entry[value_key]
        if scenario in data:
            data[scenario][method] = value
    
    # Convert data dictionary into a DataFrame
    df = pd.DataFrame(data).T  # Transpose to have scenarios as rows and methods as columns
    
    # Force additional methods if specified
    if force_methods is not None:
        for force_method in force_methods:
            if force_method not in df:
                methods += [force_method]
                df[force_method] = None  # or 0 if you prefer to fill with zeros
    
    # Apply display names to methods
    df.columns = [method_display_names.get(col, col) for col in df.columns]
    df.index = display_names

    # Plotting the table
    fig, ax = plt.subplots(figsize=(12, 8))
    ax.axis('off')  # Hide axes

    # Create a table from the DataFrame
    table = ax.table(cellText=df.values,
                     rowLabels=df.index,
                     colLabels=df.columns,
                     cellLoc='center',
                     loc='center',
                     colColours=['#f2f2f2'] * len(df.columns),  # Light gray for column headers
                     rowColours=['#f2f2f2'] * len(df.index))   # Light gray for row headers

    # Set font sizes
    table.auto_set_font_size(False)
    table.set_fontsize(fontsize)
    table.scale(1, 1.5)  # Adjust scale as necessary
    
    # Save the table as a PDF
    plt.tight_layout()
    plt.savefig(fp_figure, format='pdf')
    plt.close()
    
def gen_comparison_by_scenario_name_all(fp_folder_aghf, fp_folder_croco, fp_folder_alig, fp_folder_store, 
                                        fn_store, fp_folder_params, list_fn_params, scenario_order, method_colors,
                                        method_display_names, y_log_u2, y_log_t_solve, force_methods=[]):

    folders_aghf = [] if fp_folder_aghf is None else [ f for f in os.listdir(fp_folder_aghf) if f.endswith("csv") ]
    folders_croco = [] if fp_folder_croco is None else os.listdir(fp_folder_croco)
    folders_alig = [] if fp_folder_alig is None else os.listdir(fp_folder_alig)
    
    all_scenario_names = get_all_scenario_names(fp_folder_params, list_fn_params)
    all_dict_data = [ ]
    
    for scenario_name in all_scenario_names:
        res_aghf = group_results(scenario_name, fp_folder_aghf, folders_aghf)
        res_croco = group_results(scenario_name, fp_folder_croco, folders_croco)
        res_alig = group_results(scenario_name, fp_folder_alig, folders_alig)
        if res_aghf is not None:
            all_dict_data.append(res_aghf)
        if res_croco is not None:
            all_dict_data.append(res_croco)
        if res_alig is not None:
            all_dict_data.append(res_alig)
        
    fp_u2 = os.path.join(fp_folder_store, f"u2_{fn_store}.pdf")
    fp_t_solve = os.path.join(fp_folder_store, f"t_solve_{fn_store}.pdf")
        
    gen_comparison_by_scenario_name(all_dict_data, fp_u2, "avg_u2", scenario_order, 
                                    method_colors, method_display_names, y_log_u2, force_methods)
    gen_comparison_by_scenario_name(all_dict_data, fp_t_solve, "avg_t_solve", scenario_order,
                                    method_colors, method_display_names, y_log_t_solve, force_methods)