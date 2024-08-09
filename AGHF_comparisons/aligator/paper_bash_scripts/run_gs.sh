#!/bin/bash

# Navigate to the working directory
cd /home/$(whoami)/repos/AGHF/AGHF_comparisons/aligator

# Activate the conda environment
echo "Activating conda environment 'default_python_aligator'..."
conda activate default_python_aligator

echo "Running: grid_search_scripts.kinova.constrained.paper_parallel_scenario_65_obs"
python3 -m grid_search_scripts.kinova.constrained.paper_parallel_scenario_65_obs

echo "Running: grid_search_scripts.digit.constrained.paper_parallel_scenario_1_obs"
python3 -m grid_search_scripts.digit.constrained.paper_parallel_scenario_1_obs
