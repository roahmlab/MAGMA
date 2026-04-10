# BLAZE & PHLAME -- Experiment 3, Box Obstacles

Comparison experiments for kinodynamic motion planning on a 7-DOF Kinova Gen3 manipulator with obstacle avoidance constraints.

**BLAZE** uses a two-phase approach (Phase 1 + Phase 2), while **PHLAME** uses a single-phase approach (Phase 2 only). Both methods are toggled via the `skip_ph1` and `force_ph2` flags in the experiment runner.



## Setting up
1. `cd AGHF/ps_aghf`
2. Create a conda environment using the provided yaml file by running `conda env create --name ps_aghf -f new_ps_aghf_v1_env.yml`
3. Compile the pybinding: `cd AGHF/ps_aghf/cpp/` and `make`.
4. `conda activate ps_aghf`
 
 5.
```
export PYTHONPATH="<your_aghf_directory>/ps_aghf/src/ps_aghf":"${PYTHONPATH}"
export PYTHONPATH="<your_aghf_directory>/ps_aghf/src/":"${PYTHONPATH}"
```
## Directory Structure

All experiment scripts are located under:
```
AGHF/ps_aghf/timing_scripts/constrained/
```

| File | Method | Description |
|------|--------|-------------|
| `rss_kino_EXP3_ph1_ph2_part1.py` | BLAZE | Solver -- runs Phase 1 + Phase 2 |
| `rss_kino_EXP3_ph1_ph2_part2.py` | BLAZE | Post-processing and result aggregation(can be skipped) |
| `rss_kino_exp3_ph2_only_part1.py` | PHLAME | Solver -- runs Phase 2 only |
| `rss_kino_exp3_ph2_only_part2.py` | PHLAME | Post-processing and result aggregation(can be skipped) |

## Running the Experiments

From `AGHF/ps_aghf/timing_scripts/constrained/`:

### BLAZE (Phase 1 + Phase 2)

```bash
python3 rss_kino_EXP3_ph1_ph2_part1.py
```

### PHLAME (Phase 2 only)

```bash
python3 rss_kino_exp3_ph2_only_part1.py
```

Both scripts are self-contained with all parameters hardcoded (no command-line arguments required). The solver writes results (pickle and CSV files) to output directories named `post_rss_kinova_timing_exp3_repeat={i}`.

### Analyzing Results

The `part2` scripts aggregate results across repetitions and print summary statistics (solve times, constraint violations, control cost). These can be skipped if only the raw solver output is needed.

```bash
python3 rss_kino_EXP3_ph1_ph2_part2.py    # BLAZE results
python3 rss_kino_exp3_ph2_only_part2.py    # PHLAME results
```

> **Note:** The `part2` scripts have hardcoded paths to result directories that may need to be updated to match your local output location.

## Phase Control Flags

The phase behaviour is controlled by two flags passed to `experiment.run_parallel()`:

| Flag | BLAZE | PHLAME |  
|------|-------|--------|
| `skip_ph1` | `False` | `True` |
| `force_ph2` | `True` | `True` |

## Key Solver Parameters

| Parameter | BLAZE | PHLAME |
|-----------|-------|--------|
| Timeout | 60 s | 120 s |
| Parallel solve workers | 1 | 10 |
| Abs / Rel tolerance | 1e-4 / 1e-4 | 1e-4 / 1e-4 |
| K (stiffness) | 1e5 | 1e5 |
| s_max | 500 | 500 |


## Forward Simulation Constraint Checking Tolerances

During post-processing, `PostProcessingFwdSuccess` runs a forward simulation and checks constraint satisfaction (joint limits, velocity limits, input limits, and obstacle avoidance). The constraint bounds are relaxed by configurable tolerance buffers before checking:

- **`tol_pos`** -- Widens the joint position limits by this amount (rad) in both directions.
- **`tol_vel`** -- Widens the joint velocity limits by this amount (rad/s) in both directions.
- **`tol_input`** -- Widens the torque/input limits by this amount (Nm) in both directions.
- **`tol_obs`** -- Shrinks obstacle radii by this amount (m), i.e., allows the trajectory to come closer to obstacles before flagging a violation.

| Tolerance | BLAZE | PHLAME |
|-----------|-------|--------|
| `tol_pos` | 0.5 | 0.05 |
| `tol_vel` | 0.5 | 0.05 |
| `tol_input` | 0.00 | 0.05 |
| `tol_obs` | 0.05 | 0.01 |

These are set in the `part1` scripts and passed to the `PostProcessingFwdSuccess` constructor. To tighten or relax the constraint checks, edit these values directly in the script.

## Scenarios

Both methods run over the same 8 scenario indices: `[2, 4, 16, 17, 18, 19, 20, 21]`, each representing a distinct obstacle configuration for the Kinova manipulator.
