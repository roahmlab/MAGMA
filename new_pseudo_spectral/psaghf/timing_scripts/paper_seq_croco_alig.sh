cd /home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl
conda activate croco_env
python3 -m timing_scripts.time_seq_all
conda deactivate

cd /home/cesarch/repos/AGHF/AGHF_comparisons/aligator
conda activate default_python_aligator
python3 -m timing_scripts.time_seq_all
conda deactivate