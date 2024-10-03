# Pseudo - Spectral Affine Geometric Heat Flow

## Installation instructions for development
1. Clone the repo
2. Checkout to cleaned_new_ps: `git checkout cleaned_new_ps` ( if this doesn't work do `git fetch --all`).
3. Create a conda environment using the provided yaml file by running `conda env create --name ps_aghf -f new_ps_aghf_v1_env.yml`
4. Activate the conda environment `conda activate ps_aghf`.
5. Compile the pybinding: `cd AGHF/ps_aghf/cpp/` and `make`. Note, This step will fail in Mac unfortunately.

## Running tests
1. `cd AGHF/ps_aghf`
2. `conda activate ps_aghf`
3. 
```
export PYTHONPATH="<your_aghf_directory>/ps_aghf/src/ps_aghf":"${PYTHONPATH}"
export PYTHONPATH="<your_aghf_directory>/ps_aghf/src/":"${PYTHONPATH}"
```
4. Run tests
    - `python3 tests/test_utils.py`
    - `python3 tests/test_cheb.py`
    - `python3 tests/test_experiment.py`
    - `python3 tests/test_lti.py`

## Installation instructions for usage
TBA