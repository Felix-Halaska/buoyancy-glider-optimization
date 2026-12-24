import scipy as sp
import numpy as np
import pandas as pd
from scipy.integrate import solve_ivp
import matplotlib

matplotlib.use("TkAgg")  # Or 'QtAgg' if you installed PyQt
import matplotlib.pyplot as plt

from modeling_helper_funcs import state_transition, slocum_eoms

# constants
rho_water = 1 #g/cc

# control input constraints
v_b_lower = -250
v_b_upper = 250
r_p_lower = 0
r_p_upper = 1

m_b_lower = v_b_lower / 1000
m_b_upper = v_b_upper / 1000


#set ics
x = 0
z = 0
theta_deg = 0
theta = np.deg2rad(theta_deg)
x_dot = 0.1
z_dot = 0.1
theta_dot = 0

ics = (x, z, theta, x_dot, z_dot, theta_dot)

#set tspan
t_span = [0, 1000]

sweep_res = 20


position_sweep = np.asarray(
    [
        np.zeros(sweep_res),
        np.linspace(r_p_lower, r_p_upper, sweep_res),
    ]
).T

mass_sweep = np.asarray(
    [
        np.linspace(m_b_lower, m_b_upper, sweep_res),
        np.zeros(sweep_res),
    ]
).T


def integration_stability_parameter_sweep(state_vec):
    res_sweep = []
    for s_v in state_vec:
        print(f"state: {s_v}")
        res = state_transition(ics, s_v, t_span)
        res_sweep.append([max(res.y[0]), max(res.y[1]), max(res.y[2]), max(res.y[3]), max(res.y[4]), max(res.y[5])])
    return res_sweep


position_res = np.array(integration_stability_parameter_sweep(position_sweep))
mass_res = np.array(integration_stability_parameter_sweep(mass_sweep))


# Create a 2x2 grid of plots
fig, axs = plt.subplots(nrows=2, ncols=3, figsize=(8, 6), layout="constrained")

fig.get_layout_engine().set(w_pad=0.15, h_pad=0.15, wspace=0.12, hspace=0.12)

fig.suptitle("Ballast Mass Sweep Results", fontsize=16)

axs[0,0].scatter(mass_sweep[:,0], mass_res[:,0])
axs[0,0].set_xlabel("Ballast Mass [cc]")
axs[0,0].set_ylabel("Maximum Forward Position [m]")
axs[0,0].set_title("Forward Position")

axs[0,1].scatter(mass_sweep[:,0], mass_res[:,1])
axs[0,1].set_xlabel("Ballast Mass [cc]")
axs[0,1].set_ylabel("Maximum Vertical Position [m]")
axs[0,1].set_title("Vertical Position")

axs[0,2].scatter(mass_sweep[:,0], np.rad2deg(mass_res[:,2])%360)
axs[0,2].set_xlabel("Ballast Mass [cc]")
axs[0,2].set_ylabel("Maximum Angle [Deg]")
axs[0,2].set_title("Angular Position")

axs[1,0].scatter(mass_sweep[:,0], mass_res[:,3])
axs[1,0].set_xlabel("Ballast Mass [cc]")
axs[1,0].set_ylabel("Maximum Forward Velocity [m/sec]")
axs[1,0].set_title("Forward Velocity")

axs[1,1].scatter(mass_sweep[:,0], mass_res[:,4])
axs[1,1].set_xlabel("Ballast Mass [cc]")
axs[1,1].set_ylabel("Maximum Vertical Velocity [m/sec]")
axs[1,1].set_title("Vertical Velocity")

axs[1,2].scatter(mass_sweep[:,0], np.rad2deg(mass_res[:,5])%360)
axs[1,2].set_xlabel("Ballast Mass [cc]")
axs[1,2].set_ylabel("Maximum Angular Velocity [deg/sec]")
axs[1,2].set_title("Angular Velocity")

plt.savefig("images/ballast_mass_sweep.png", dpi=300, bbox_inches="tight")
plt.show()



# Create a 2x2 grid of plots
fig, axs = plt.subplots(nrows=2, ncols=3, figsize=(8, 6), layout="constrained")

fig.get_layout_engine().set(w_pad=0.15, h_pad=0.15, wspace=0.12, hspace=0.12)

fig.suptitle("Mass Position Sweep Results", fontsize=16)

axs[0,0].scatter(position_sweep[:,1], position_res[:,0])
axs[0,0].set_xlabel("Mass Position [m]")
axs[0,0].set_ylabel("Maximum Forward Position [m]")
axs[0,0].set_title("Forward Position")

axs[0,1].scatter(position_sweep[:,1], position_res[:,1])
axs[0,1].set_xlabel("Mass Position [m]")
axs[0,1].set_ylabel("Maximum Vertical Position [m]")
axs[0,1].set_title("Vertical Position")

axs[0,2].scatter(position_sweep[:,1], np.rad2deg(position_res[:,2])%360)
axs[0,2].set_xlabel("Mass Position [m]")
axs[0,2].set_ylabel("Maximum Angle [Deg]")
axs[0,2].set_title("Angular Position")

axs[1,0].scatter(position_sweep[:,1], position_res[:,3])
axs[1,0].set_xlabel("Mass Position [m]")
axs[1,0].set_ylabel("Maximum Forward Velocity [m/sec]")
axs[1,0].set_title("Forward Velocity")

axs[1,1].scatter(position_sweep[:,1], position_res[:,4])
axs[1,1].set_xlabel("Mass Position [m]")
axs[1,1].set_ylabel("Maximum Vertical Velocity [m/sec]")
axs[1,1].set_title("Vertical Velocity")

axs[1,2].scatter(position_sweep[:,1], np.rad2deg(position_res[:,5])%360)
axs[1,2].set_xlabel("Mass Position [m]")
axs[1,2].set_ylabel("Maximum Angular Velocity [deg/sec]")
axs[1,2].set_title("Angular Velocity")

plt.savefig("images/mass_position_sweep.png", dpi=300, bbox_inches="tight")
plt.show()