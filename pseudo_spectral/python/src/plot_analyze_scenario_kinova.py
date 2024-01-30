from utils.cheb import get_q_func_q_mat
from aghf.expe import analyze_scenario_result
import matplotlib.pyplot as plt
import ipdb
import pinocchio as pin
from aghf.fwd_simulation import ode_fwd_integrate
from utils.extra import load_from_pickle
from scipy.integrate import solve_ivp
from utils.cheb import get_resultant_trajectory
from scipy.io import savemat


fp_urdf = "/home/cesarch/repos/AGHF/AGHF_comparisons/urdfs/kinova.urdf"
fp_scenario = "/home/cesarch/repos/AGHF/pseudo_spectral/python/exp_kino_no_obs/world_58_k=100000.0_smax=100.pkl"
# fp_scenario = "/home/cesarch/repos/AGHF/pseudo_spectral/python/temp_exp/world_58_k=10.0_smax=100.pkl"


model = pin.buildModelFromUrdf(fp_urdf)
all_results = load_from_pickle(fp_scenario)
data = all_results[0]

x0 = data['x0']
xf = data['xf']
NB = data['NB']
aps = data['sol'][-1, :].squeeze()
N = data['N']
k = data['k']
# data_challen = {
#     'x0': x0,
#     'xf': xf,
#     'NB': NB,
#     'aps': aps,
#     'N': N,
#     'k': k,
# }
# savemat(f'aps_kinova_no_obs_k={k}_avg_control_debug.mat', data_challen)
# ipdb.set_trace()

# extract average control
s_span, avg_control_vec, last_U_real, t = analyze_scenario_result(fp_scenario, fp_urdf)
print("Last average control: ", avg_control_vec[-1])

# to compute for any time
q_func, q_mat = get_q_func_q_mat(t, N)

# forward simulate
t_simul = [-1, 1]
lam_ode = lambda tau, x: ode_fwd_integrate(tau, x, last_U_real, t, model)
solution = solve_ivp(lam_ode, t_simul, x0.squeeze(), method='RK45', t_eval=t)
q_fwd = solution.y[ : NB, :].T
qd_fwd = solution.y[NB :, :].T

# extract aghf solution
result_traj, q_states, q_dot_states = get_resultant_trajectory(aps, N, NB, x0, xf, t, q_mat)

# Plot fwd simulated vs aghf solution
fig, axs = plt.subplots(2, NB, figsize=(15, 8), sharex=True)
for i in range(NB):
    axs[0, i].plot(t, q_fwd[:, i], label=f'q{i+1} FWD')
    axs[0, i].plot(t, q_states[:, i], label=f'q{i+1} SOLUTION')

    axs[0, i].set_ylabel(f'q{i+1}')
    axs[0, i].legend()
    axs[0, i].grid(True)

# Plot q_dot states in the second row
for i in range(NB):
    axs[1, i].plot(t, qd_fwd[:, i], label=f'q_dot{i+1} FWD', linestyle='dashed')
    axs[1, i].plot(t, q_dot_states[:, i], label=f'q_dot{i+1} SOLN')
    axs[1, i].set_xlabel('Time')
    axs[1, i].set_ylabel(f'q_dot{i+1}')
    axs[1, i].legend()
    axs[1, i].grid(True)

plt.figure()
plt.plot(s_span, avg_control_vec)
# plt.yscale('log')
# plt.xscale('log')
plt.title('Average control along - s')

plt.figure()
plt.plot(t, last_U_real.T)
plt.title('Input for solution')

plt.show()

