import numpy as np
import matplotlib.pyplot as plt
from scikits.odes.odeint import odeint

STOP_CRITERIA = 1

def rhs(t, y, ydot):
    ydot[0] = -1

def rootfn(t, y, g, user_data=None):
    print(f"att t = {t}, y = {y}")
    g[0] = np.linalg.norm(y) - STOP_CRITERIA

def solve(y0, tout, **roots):
    return odeint(rhsfun=rhs, tout=tout, y0=y0, **roots)

y0 = np.array([2.0])
tout = np.linspace(0, 5, 100)
roots = {
    'rootfn' : rootfn,
    'nr_rootfns' : 1,
}

res = solve(y0, tout, **roots)

print(f"the algo truncate at {res.roots.t}")
# breakpoint()

plt.plot(res.values.t, res.values.y)
plt.xlim(0, 5) 
plt.ylim(0, 5) 

plt.savefig('rootfn_exp.png')