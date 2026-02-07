#!/bin/bash

# Navigate to the working directory
cd /home/$(whoami)/repos/AGHF/AGHF_comparisons/aligator

# Activate the conda environment
echo "Activating conda environment 'default_python_aligator'..."
conda activate default_python_aligator

# echo "Running: grid_search_scripts.kinova.constrained.paper_parallel_kinova_scenario_obstacles"
# python3 -m grid_search_scripts.kinova.constrained.paper_parallel_kinova_scenario_obstacles

# echo "Running: grid_search_scripts.digit.constrained.paper_parallel_scenario_1_obs"
# python3 -m grid_search_scripts.digit.constrained.paper_parallel_scenario_1_obs

# echo "Running: grid_search_scripts.digit.constrained.paper_parallel_scenario_2_11_obs"
# python3 -m grid_search_scripts.digit.constrained.paper_parallel_scenario_2_11_obs

# echo "Running: grid_search_scripts.kinova.constrained.paper_parallel_kinova_scenario_obstacles_zeros"
# python3 -m grid_search_scripts.kinova.constrained.paper_parallel_kinova_scenario_obstacles_zeros

# -------------------------------------------
# echo "Running: grid_search_scripts.kinova.constrained.paper_parallel_kinova_scenario_obstacles_line_and_rnea"
# python3 -m grid_search_scripts.kinova.constrained.paper_parallel_kinova_scenario_obstacles_line_and_rnea

# echo "Running: grid_search_scripts.kinova.constrained.paper_parallel_kinova_scenario_obstacles_u_rollout_x"
# python3 -m grid_search_scripts.kinova.constrained.paper_parallel_kinova_scenario_obstacles_zeros_u_rollout_x

# echo "Running: grid_search_scripts.kinova.constrained.paper_parallel_kinova_scenario_obstacles_x0_rnea_rollout"
# python3 -m grid_search_scripts.kinova.constrained.paper_parallel_kinova_scenario_obstacles_x0_rnea_rollout
# python3 -m grid_search_scripts.kinova.constrained.paper_parallel_kinova_scenario_obstacles
