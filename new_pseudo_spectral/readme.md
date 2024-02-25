# Pseudo - Spectral Affine Geometric Heat Flow

## Installation instructions

1. Build and install Pinocchio from [source](https://stack-of-tasks.github.io/pinocchio/download.html)
2. Install Sundials version 6.7.0 from [here](https://github.com/LLNL/sundials/releases) follwing these[instructions](https://sundials.readthedocs.io/en/latest/Install_link.html).
3. Create and activate a conda environment
4. Install pinocchio using conda `conda install pinocchio -c conda-forge`
5. Install scikits.odes 2.7.0 using pip. *NOTE:* the official installation [instructions](https://scikits-odes.readthedocs.io/en/stable/installation.html) say that you require Sundials 5.1.0 but that is wrong! You need **Sundials 6.7.0** as specified in step 2.
6. Install other required libraries in python using pip(about the specific version I am not sure, the latest or any that resolves dependency issues should work):
    - pebble
    - numpy
    - pandas
    - tqdm
    - (probably others that I forgot).
7. Go to cpp and compile using the Makefile.
8. (optional) Run the tests in psaghf/tests/*
9. Now you can use the module ps_aghf
10. In scripts/ you will see examples of its usage.
