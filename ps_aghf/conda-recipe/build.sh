#!/bin/bash
set -e  # Exit on error

# Activate the conda environment to access dependencies
conda install --yes --file requirements.txt

# Install pip dependencies
pip install -r requirements_pip.txt

# Change to the cpp directory and build the C++ code
cd cpp
make