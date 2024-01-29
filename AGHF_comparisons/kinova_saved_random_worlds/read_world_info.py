import numpy as np
from scipy.io import loadmat

idx = 19
world_data = loadmat('world_' + str(idx) + '.mat')
trail_data = loadmat('trail_' + str(idx) + '.mat')

start = world_data['start']
goal = world_data['goal']
obstacles_array = world_data['obstacles_array']
obstacles = np.zeros((obstacles_array.shape[1], 4))

for i in range(obstacles_array.shape[1]):
    obstacles[i, :3] = obstacles_array[0, i][:, 0] # center
    obstacles[i, -1] = np.min(np.diag(obstacles_array[0, i][:, 1:])) # choose the smallest generator as radius


