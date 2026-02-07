conda init

cd /home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl
conda activate croco_env
python3 -m timing_scripts.paper_time_seq_unc_single_param
conda deactivate

cd /home/cesarch/repos/AGHF/AGHF_comparisons/aligator
conda activate default_python_aligator
python3 -m timing_scripts.time_seq_single_param_cons
conda deactivate