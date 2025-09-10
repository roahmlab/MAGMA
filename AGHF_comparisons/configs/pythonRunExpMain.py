import numpy as np
from scipy.io import loadmat, savemat
import time

configAll = loadmat('random_config_pendulumns.mat')

save_path = 'blahblah/'
AGHF_path = '/home/roahmlab/Documents/AGHF/AGHF_comparisons/urdf/pendulums/'

for n_links in range(2,8):
    urdf_filename = AGHF_path + 'pen-' + str(n_links) + '.urdf'

    # initialize the robot here

    for trail_idx in range(1,101):
        start = configAll['startAll'][:n_links, trail_idx-1]
        goal = configAll['goalAll'][:n_links, trail_idx-1]

        print(start)

        start_time = time.time()

        # run the code here

        runtime = time.time() - start_time

        # store the states and control inputs
        x = []
        u = []

        save_filename = save_path + '_n' + str(n_links) + '_trail' + str(trail_idx) + '.mat'
        savemat(save_filename, {'start': start, 'goal': goal, 'x': x, 'u': u, 'runtime': runtime})