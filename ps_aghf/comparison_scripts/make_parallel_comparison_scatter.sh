cd /home/$(whoami)/repos/AGHF/new_pseudo_spectral/psaghf

conda activate ps_aghf

# python3 -m comparison_scripts.paper_compare_pendulums
# python3 -m comparison_scripts.paper_compare_scenario_13
# python3 -m comparison_scripts.paper_compare_scenario_65
# python3 -m comparison_scripts.paper_compare_scenario_step
# python3 -m comparison_scripts.paper_compare_step_scenario_1

python3 -m comparison_scripts.paper_compare_pendulums
python3 -m comparison_scripts.paper_compare_kinova_no_obstacles
python3 -m comparison_scripts.paper_compare_scenario_step
python3 -m comparison_scripts.paper_compare_kinova_obstacles
python3 -m comparison_scripts.paper_compare_digit_obstacles