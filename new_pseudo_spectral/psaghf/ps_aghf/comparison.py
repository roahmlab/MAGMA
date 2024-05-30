"""
Functions to compare the results of crocoddyl and AGHF
"""

import numpy as np
import pandas as pd
import ipdb
import matplotlib.pyplot as plt

def get_best_pset(gr_df, cols_sort, ascending, top_k, pset_keys):
    """
    Selects the top k rows from a dataframe after sorting it based on specified columns.

    Args:
        gr_df (pd.DataFrame): The dataframe to be sorted and filtered.
        cols_sort (list of str): The columns to sort the dataframe by.
        ascending (bool or list of bool): Sort order for each column. True for ascending, False for descending.
        top_k (int): The number of top rows to select after sorting.
        pset_keys (list of str): The keys to include in the resulting dictionaries.

    Returns:
        list of dict: A list of dictionaries containing the top k rows with specified keys.
    """
    res = []
    gr_sorted = gr_df.sort_values(by=cols_sort, ascending=ascending)
    for ii in range(top_k):
        res.append({k: gr_sorted[k].iloc[ii] for k in pset_keys})
    return res

def make_boxplot(base_df, best_pset_list, cols_plot, pset_keys, sup_title_str, u_max, t_max):
    """
    Creates boxplots for specified columns of a filtered dataframe, with custom y-axis limits.

    Args:
        base_df (pd.DataFrame): The base dataframe to filter and plot.
        best_pset_list (list of dict): The list of best parameter sets to filter the dataframe.
        cols_plot (list of str): The columns to create boxplots for.
        pset_keys (str): The keys to group the boxplots by.
        sup_title_str (str): The overall title for the figure.
        u_max (float): The maximum value for the first y-axis.
        t_max (float): The maximum value for the second y-axis.

    Returns:
        None
    """
    filt_df = filter_df(base_df, best_pset_list)
    fig, axes = plt.subplots(nrows=1, ncols=len(cols_plot), figsize=(20, 5))
    for ii, (ax, col) in enumerate(zip(axes, cols_plot)):
        filt_df.boxplot(column=col, by=pset_keys, ax=ax)
        ax.tick_params(axis='x', rotation=45)  # Rotate x-axis labels
        if ii == 0:
            ax.set_ylim(0, u_max + 2.5 * u_max)
        elif ii == 1:
            ax.set_ylim(0, t_max + 2.5 * t_max)

    plt.tight_layout()
    plt.suptitle(sup_title_str)

def filter_df(in_df, list_dict):
    """
    Filters in_df based on the conditions in list_dict. Any of the conditions has to be satisfied.

    Parameters:
    - in_df (pd.DataFrame): The input DataFrame to be filtered.
    - list_dict (list of dict): A list of dictionaries, where each dictionary contains conditions.

    Returns:
    - pd.DataFrame: The filtered DataFrame.
    """
    # Start with a False condition to combine others with OR logic
    combined_condition = pd.Series([False] * len(in_df))
    
    for conditions in list_dict:
        # Start with a True condition for AND logic within this dictionary
        condition = pd.Series([True] * len(in_df))
        
        for col, value in conditions.items():
            condition &= (in_df[col] == value)
        
        # Combine with the existing combined_condition using OR logic
        combined_condition |= condition
    
    # Filter the DataFrame based on the combined condition
    res_df = in_df[combined_condition]
    
    return res_df
