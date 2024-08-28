#!/bin/bash

# Navigate to the working directory
cd /home/$(whoami)/repos/AGHF/new_pseudo_spectral/psaghf

# Activate the conda environment
echo "Activating conda environment 'ps_aghf'..."
conda activate ps_aghf

# # Run the Python scripts with informative messages
# echo "Running tuning script for pendulums: unconstrained paper_parallel_1_5_swingup_gs"
# python3 -m tuning_scripts.pendulums.unconstrained.paper_parallel_1_5_swingup_gs



# echo "Running tuning script for Digit: unconstrained paper_parallel_digit_scenario_step"
# python3 -m tuning_scripts.digit.unconstrained.paper_parallel_digit_scenario_step

# # Run constrained experiments


# echo "Running tuning_scripts.digit.constrained.paper_parallel_digit_scenario_1_obs"
# python3 -m tuning_scripts.digit.constrained.paper_parallel_digit_scenario_1_obs



# part 2
# echo "Running tuning script for Kinova: unconstrained paper_parallel_kinova_scenario_no_obstacles"
# python3 -m tuning_scripts.kinova.unconstrained.paper_parallel_kinova_scenario_no_obstacles

# echo "Running tuning_scripts.kinova.constrained.paper_parallel_kinova_scenario_obstacles"
# python3 -m tuning_scripts.kinova.constrained.paper_parallel_kinova_scenario_obstacles


echo "Running tuning_scripts.digit.constrained.paper_parallel_digit_scenario_2_11"
python3 -m tuning_scripts.digit.constrained.paper_parallel_digit_scenario_2_11

# python3 -m tuning_scripts.digit.constrained.paper_parallel_digit_scenario_2
# python3 -m tuning_scripts.digit.constrained.paper_parallel_digit_scenario_4
# python3 -m tuning_scripts.digit.constrained.paper_parallel_digit_scenario_6
# python3 -m tuning_scripts.digit.constrained.paper_parallel_digit_scenario_8
# python3 -m tuning_scripts.digit.constrained.paper_parallel_digit_scenario_10


conda deactivate
