cd /home/$(whoami)/repos/AGHF/new_pseudo_spectral/psaghf

conda activate ps_aghf

python3 -m timing_scripts.constrained.paper_obstacles_digit
python3 -m timing_scripts.constrained.paper_obstacles_kinova
python3 -m timing_scripts.unconstrained.paper_pendulums
python3 -m timing_scripts.unconstrained.paper_kinova
python3 -m timing_scripts.unconstrained.paper_digit
