# Pseudo - Spectral Affine Geometric Heat Flow

## Installation instructions
1. Create a conda environment using the provided yaml file by running `conda env create --name ps_aghf -f ps_aghf_v1_env.yml`. This should install pinnochio and all the dependencies
2. Activate the conda environment using `conda activate ps_aghf`
3. Install Sundials version 6.7.0 from [here](https://github.com/LLNL/sundials/releases) following Section 15 [here](https://sundials.readthedocs.io/en/latest/sundials/Install_link.html#acquiring-sundials). After uncompressing the sundials solver source files follow the instructions [here](https://sundials.readthedocs.io/en/latest/sundials/Install_link.html#configuring-building-and-installing-on-unix-like-systems) for Linux system and Section 2.2.7 [here](https://sundials.readthedocs.io/en/latest/sundials/Install_link.html#configuring-building-and-installing-on-windows) for Windows.
4. To test that it has been installed correctly run the following:
    - `cd <your_sundials_install_dir>/examples/sunnonlinsol/newton`
    - `make`
    - `./test_sunnonlinsol_newton`
    - If the installation was successful you will see the following output message:
     ```Solution:
            y1 = 0.779412
            y2 = 0.496611
            y3 = 0.369923
            Solution Error:
            e1 = -0.00578453
            e2 = 1.0143e-08
            e3 = 1.47767e-08
            Number of nonlinear iterations: 6
            SUCCESS```
5. Next install scikits.odes 2.7.0 using pip. 
    - First verify that you have the following dependencies:
    ```
    - numpy (automatically dealt with if using pip >=10)
    - Python header files (python-dev/python3-dev on Debian/Ubuntu-based distributions, python-devel on Fedora)
    - C compiler
    - Fortran compiler (e.g. gfortran)
    - Sundials 6.7.0
    ```
    - Next install scikits ode using `pip install scikits.odes`

*ADDITIONAL NOTE:* if you installed Sundials in a non standard location such as `/usr/` or `/usr/local/` then be sure to do the following before installing scikits.odes so that scikits.odes knows where to find your sundials installation:
    - In the terminal, run `export SUNDIALS_INST=<your_sundials_install_dir>`
    - Add the following line to your bashrc: `export LD_LIBRARY_PATH="<your_sundials_install_dir>/lib/:$LD_LIBRARY_PATH"`
    - Run `pip install scikits.odes` to install scikits odes

6. To test that sundials and scikits.odes were correctly installed run `python3 new_pseudo_spectral/installation_tests/scikits_odes_test.py`. If it runs successfully you should see a plot of the vanderpol oscillator dynamics pop up.
7. In `new_pseudo_spectral/psaghf` create the directory `pybindind_lib` and create an empty `__init__.py` script so that that folder can be found on the python path
8. Go to `new_pseudo_spectral/cpp` and compile the Makefile
9. To ensure that the AGHF modules are on your python search path run `export PYTHONPATH="<path_to_psasghf_directory>:$PYTHONPATH"`
10. Run the following from the `new_pseudo_spectral/psaghf` directory to ensure that all the AGHF functionalities are working correctly. You should pass each of these unittests:
    - `python tests/test_utils.py`
    - `python tests/test_cheb.py`
    - `python tests/test_experiment.py`
    - `python tests/test_lti.py`
