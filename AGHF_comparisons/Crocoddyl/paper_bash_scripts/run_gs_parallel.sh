#!/bin/bash

# Navigate to the working directory
cd /home/$(whoami)/repos/AGHF/AGHF_comparisons/Crocoddyl

# Activate the conda environment
echo "Activating conda environment 'croco_env'..."
conda activate croco_env

# Run the Python scripts with informative messages
# echo "Running grid search script for pendulums: unconstrained paper_paralllel_swingup"
# python3 -m grid_search_scripts.unconstrained.pendulums.paper_parallel_swingup

# echo "Running grid search script for Kinova: unconstrained paper_parallel_kinova_scenario_no_obs"
# python3 -m grid_search_scripts.unconstrained.kinova.paper_parallel_kinova_scenario_no_obs

# echo "Running grid search script for Digit: unconstrained paper_paralllel_scenario_step"
# python3 -m grid_search_scripts.unconstrained.digit.paper_parallel_scenario_step

# echo "Running  grid_search_scripts.constrained.kinova.paper_parallel_kinova_obstacles"
# python3 -m grid_search_scripts.constrained.kinova.paper_parallel_kinova_obstacles

# echo "Running grid_search_scripts.constrained.digit.paper_parallel_digit_step_obstacle_sc_1"
# python3 -m grid_search_scripts.constrained.digit.paper_parallel_digit_step_obstacle_sc_1

echo "Running grid_search_scripts.constrained.digit.paper_parallel_digit_step_obstacles_sc_2_11"
python3 -m grid_search_scripts.constrained.digit.paper_parallel_digit_step_obstacles_sc_2_11


conda deactivate