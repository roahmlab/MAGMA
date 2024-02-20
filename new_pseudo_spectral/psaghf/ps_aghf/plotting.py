# provisionary functions to plot
import numpy as np
import matplotlib.pyplot as plt
import ipdb

def plot_along_s_span(df, fp_str, s_max=None):

    # compute quantities along the way

    curr_df = df[df.fp == fp_str]
    action_functional_vec = curr_df['action_functional'].iloc[0]
    vel_dif_vec = curr_df['vel_dif'].iloc[0]
    accel_dif_vec = curr_df['accel_dif'].iloc[0]
    norm_dps_values_ds_vec = curr_df['norm_dps_values_ds'].iloc[0]
    u_sq_vec = curr_df['u_sq'].iloc[0]
    real_s_span = curr_df['real_s_span'].iloc[0]
    ipdb.set_trace()
    if s_max is not None:
        idx = np.argmin( np.abs( real_s_span - s_max ) )
        print("actual s_max to be used: ", real_s_span[idx] )
        real_s_span = real_s_span[ : idx]
        action_functional_vec = action_functional_vec[ : idx]
        vel_dif_vec = vel_dif_vec[ : idx]
        accel_dif_vec = accel_dif_vec[ : idx]
        norm_dps_values_ds_vec = norm_dps_values_ds_vec[ : idx]
        u_sq_vec = u_sq_vec[ : idx]
        Q_fin = curr_df['Q_mat'].iloc[0][idx, :, :]
        U_fin = curr_df['U_mat'].iloc[0][idx, :, :]
    else:
        Q_fin = curr_df['Q_mat'].iloc[0][-1, :, :]
        U_fin = curr_df['U_mat'].iloc[0][-1, :, :]

    # ipdb.set_trace()
    
    fig, axs = plt.subplots(5, 1, sharex=True)  # 5 subplots in a vertical layout sharing the x-axis
    # ipdb.set_trace()
    axs[0].plot(real_s_span, action_functional_vec)
    axs[0].set_ylabel("Action Functional")
    # make the y log scale
    axs[0].set_yscale('log')
    # add grid
    axs[0].grid(True)

    axs[1].plot(real_s_span, vel_dif_vec)
    axs[1].set_ylabel("Vel Dif")
    axs[1].grid(True)

    axs[2].plot(real_s_span, accel_dif_vec)
    axs[2].set_ylabel("Accel Dif")
    axs[2].grid(True)

    axs[3].plot(real_s_span, norm_dps_values_ds_vec)
    axs[3].set_ylabel("Norm PS Values DS")
    axs[3].grid(True)

    axs[4].plot(real_s_span, u_sq_vec)
    axs[4].set_ylabel("U squared")
    axs[4].grid(True)
    plt.xlabel("s-value")  # Common x-axis label

    # plot initial u and final u. u is a matrix
    # Q_tensor = curr_df['Q_mat'].iloc[0]
    # Q_fin = Q_tensor[]

    # make a plot of Q_fin, as N subplots where N is the the dimension 2 of Q_fin
    # the x -axis is time between -1 and 1
    fig, axs = plt.subplots(Q_fin.shape[1], 1, sharex=True)  # 5 subplots in a vertical layout sharing the x-axis
    for i in range(Q_fin.shape[1]):
        axs[i].plot(Q_fin[:, i])
        axs[i].set_ylabel(f"q_{i}")
        axs[i].grid(True)
    plt.xlabel("time")  # Common x-axis label

    # ipdb.set_trace()

    fig, axs = plt.subplots(U_fin.shape[1], 1, sharex=True)  # 5 subplots in a vertical layout sharing the x-axis
    for i in range(U_fin.shape[1]):
        axs[i].plot(U_fin[:, i])
        axs[i].set_ylabel(f"u_{i}")
        axs[i].grid(True)
    plt.xlabel("time")  # Common x-axis label

    plt.show()    

def plot_final_u():
    pass