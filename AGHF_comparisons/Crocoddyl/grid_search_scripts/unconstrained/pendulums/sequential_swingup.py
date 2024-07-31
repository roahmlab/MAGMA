import os
import multiprocessing as mp

from croco_wrapper.grid_search import GridSearch

FOLDER_SCENARIOS = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/pendulum_saved_worlds" ) )

