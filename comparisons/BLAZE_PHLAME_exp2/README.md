# BLAZE & PHLAME -- Experiment 2, Spherical Obstacles

Comparison experiments for kinodynamic motion planning on a 7-DOF Kinova Gen3 manipulator using scenarios derived from AGHF solver solutions.

This experiment follows the same two-method comparison as Experiment 3: **BLAZE** (Phase 1 + Phase 2) vs. **PHLAME** (Phase 2 only), with manually tuned parameters on a set of 10 scenarios of varying difficulty.

## Prerequisites

1. Follow the installation instructions in [`AGHF/ps_aghf/readme.md`](AGHF/ps_aghf/readme.md) to set up the conda environment and compile the C++ pybindings.

2. Activate the environment and set the Python path:
   ```bash
   conda activate ps_aghf
   export PYTHONPATH="<path_to>/AGHF/ps_aghf/src/ps_aghf":"<path_to>/AGHF/ps_aghf/src/":"${PYTHONPATH}"
   ```

## Directory Structure

All experiment scripts are located under:
```
AGHF/ps_aghf/timing_scripts/constrained/
```

| File | Description |
|------|-------------|
| `ijrr_kinova_exp2_ph1_ph2_part1_manual.py` | Solver -- runs Phase 1 + Phase 2 (BLAZE) |
| `ijrr_kinova_exp2_ph1_ph2_part2_manual.py` | Post-processing and result aggregation |

## Running the Experiments

From `AGHF/ps_aghf/timing_scripts/constrained/`:

### Solver

```bash
python ijrr_kinova_exp2_ph1_ph2_part1_manual.py
```

The script is self-contained with all parameters hardcoded (no command-line arguments). Results are written to directories named `rss_kinova_timing_exp2_repeat={i}`.

To run the PHLAME (Phase 2 only) variant, set `skip_ph1=True` in the `experiment.run_parallel()` call inside the script.

### Analyzing Results

The `part2` script aggregates results across 10 repetitions and prints summary statistics including solve times, constraint violations, and control cost. This step can be skipped if only the raw solver output is needed.

```bash
python ijrr_kinova_exp2_ph1_ph2_part2_manual.py
```

> **Note:** The `part2` script has a hardcoded path to the result directory that may need to be updated to match your local output location.

## Phase Control Flags

Same as Experiment 3 -- phase behaviour is controlled by flags passed to `experiment.run_parallel()`:

| Flag | BLAZE (default) | PHLAME |
|------|-----------------|--------|
| `skip_ph1` | `False` | `True` |
| `force_ph2` | `True` | `True` |

## Key Solver Parameters

| Parameter | Value |
|-----------|-------|
| Timeout | 60 s |
| Parallel solve workers | 1 |
| Abs / Rel tolerance | 1e-4 / 1e-4 |
| K (stiffness) | 1e3 |
| s_max | 500 |
| Integration method | BDF (CVODE) |

## Forward Simulation Constraint Checking Tolerances

During post-processing, `PostProcessingFwdSuccess` runs a forward simulation and checks constraint satisfaction (joint limits, velocity limits, input limits, and obstacle avoidance). The constraint bounds are relaxed by configurable tolerance buffers before checking:

- **`tol_pos`** -- Widens the joint position limits by this amount (rad) in both directions.
- **`tol_vel`** -- Widens the joint velocity limits by this amount (rad/s) in both directions.
- **`tol_input`** -- Widens the torque/input limits by this amount (Nm) in both directions.
- **`tol_obs`** -- Shrinks obstacle radii by this amount (m), i.e., allows the trajectory to come closer to obstacles before flagging a violation.

| Tolerance | Value |
|-----------|-------|
| `tol_pos` | 0.5 |
| `tol_vel` | 0.5 |
| `tol_input` | 0.00 |
| `tol_obs` | 0.05 |

These are set in the `part1` script and passed to the `PostProcessingFwdSuccess` constructor. To tighten or relax the constraint checks, edit these values directly in the script.

## Scenarios

10 scenarios loaded from pre-computed AGHF solutions in `RSS_PHLAME2_scenarios/kinova_from_aghf_soln_exp2/`:

| Scenario | Difficulty |
|----------|-----------|
| `scenario_e_3_p7_from_aghf` | Easy |
| `scenario_e_4_p7_from_aghf` | Easy |
| `scenario_e_5_p7_from_aghf` | Easy |
| `scenario_e_7_p7_from_aghf` | Easy |
| `scenario_e_8_p7_from_aghf` | Easy |
| `scenario_h_3_p7_from_aghf` | Hard |
| `scenario_h_4_p7_from_aghf` | Hard |
| `scenario_h_7_p7_from_aghf` | Hard |
| `scenario_h_8_p7_from_aghf` | Hard |
| `scenario_h_10_p7_from_aghf` | Hard |
