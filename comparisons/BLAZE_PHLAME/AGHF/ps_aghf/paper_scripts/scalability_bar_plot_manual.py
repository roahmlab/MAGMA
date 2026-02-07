import matplotlib.pyplot as plt
import numpy as np
from paper_scripts.plotting_utils.custom_legend import HandlerTitle
import os

curr_dir = os.path.dirname(__file__)
N = [1,2,3,4,5,7]

croc_mean_solve_times = [0.003608417510986328,
                    0.03437514305114746,
                    0.03724830150604248,
                    0.5625470876693726,
                    0.5938711881637573,
                    0.6165464639663696]

croc_std_solve_times = [0.0006248292138694904, 
                   0.0024195348728943975,
                   0.0019289557102334838,
                   0.0036676422979701807,
                   0.0010463884570879997,
                   0.0016065169768034729]

blaze_mean_solve_times = [0.00504689216613765,
                          0.00999691486358638,
                          0.01874823570251458,
                          0.026169061660766553,
                          0.11698591709136959,
                          0.28315579891204834]

blaze_std_solve_times = [0.000579131938191601,
                         0.00008296270793484,
                         0.0003153752768396031,
                         0.0007115505092099284,
                         0.0006374197137751626,
                         0.0008079696325317404]

alig_mean_solve_times = [0.02574601173400879,
                         0.028714871406555174,
                         0.041197347640991214,
                         0.13759160041809082,
                         1.7036159753799438,
                         0.8521365165710449]

alig_std_solve_times = [0.0015049402932975388,
                        0.001134198360495433,
                        0.0015334582802516796,
                        0.00505195540762317,
                        0.0685316521863878,
                        0.04568121027738685]

# Plotting

# blaze_color = '#1f77b4'  # Blue
# croc_color = '#c51b8a'   # Pinkish-Purple
# alig_color = '#54278f'   # Purple

# # Define colors for each method
# blaze_color = '#1f77b4'  # Blue
# croc_color = '#ff7f0e'   # Orange
# alig_color = '#2ca02c'   # Green

# # Define colors for each method
# blaze_color = "#66C2A5"  # Blue
# croc_color = "#3288BD"   # Orange
# alig_color = "#FC8D62"   # Green

# Define colors for each method
blaze_color = "#673AB7"  # Blue
croc_color = "#00BCD4"   # Orange
alig_color = "#FDE725"   # Green



fig, ax = plt.subplots()

bar_width = 0.2
index = np.arange(len(N))

# Plot bars with error bars
ax.bar(index- bar_width, blaze_mean_solve_times, bar_width, yerr=blaze_std_solve_times, label='BLAZE', capsize=5, color=blaze_color)
ax.bar(index, croc_mean_solve_times, bar_width, yerr=croc_std_solve_times, label='Crocoddyl', capsize=5, color=croc_color)
ax.bar(index + bar_width, alig_mean_solve_times, bar_width, yerr=alig_std_solve_times, label='Aligator', capsize=5, color=alig_color)

# Set x-axis labels and ticks
ax.set_xlabel(r'$N$', fontweight='bold')
ax.set_ylabel('Solve Time [Seconds]', fontweight='bold')
# ax.set_title('Mean Solve Time vs N')
ax.set_xticks(index)
ax.set_xticklabels(N)

# Add horizontal grid lines
ax.grid(True, which='both', axis='y', linestyle='--', linewidth=0.5)

# Set y-axis to log scale
ax.set_yscale('log')

# Add legend with custom handler
handles, labels = ax.get_legend_handles_labels()
handles.insert(0, 'Methods')
labels.insert(0, '')
ax.legend(handles, labels, handler_map={'Methods': HandlerTitle()})

# Show plot
fig_save_path = os.path.join(curr_dir, 'RSS_scalability_N1-7.pdf')
plt.savefig(fig_save_path)
