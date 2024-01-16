from __future__ import print_function
import matplotlib.pyplot as plt
import numpy as np
from scikits.odes import ode


#data of the oscillator
k = 4.0
m = 1.0
#initial position and speed data on t=0, x[0] = u, x[1] = \dot{u}, xp = \dot{x}
initx = [1, 0.1]

def rhseqn(t, x, xdot):
    """ we create rhs equations for the problem"""
    xdot[0] = x[1]
    xdot[1] = - k/m * x[0]
    # print("t", t)
    print("t value: %f norm(dxdt): %f norm(x): %f" % (t, np.linalg.norm(xdot), np.linalg.norm(x)))

solver = ode('cvode', rhseqn, old_api=False)
solution = solver.solve([0., 1., 2.], initx)

# print('\n   t        Solution          Exact')
# print('------------------------------------')
# for t, u in zip(solution.values.t, solution.values.y):
#     print('{0:>4.0f} {1:15.6g} {2:15.6g}'.format(t, u[0], 
#            initx[0]*np.cos(np.sqrt(k/m)*t)+initx[1]*np.sin(np.sqrt(k/m)*t)/np.sqrt(k/m)))