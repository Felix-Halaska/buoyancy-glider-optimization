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
v_b = -10
r_p = 0

m_b = v_b / 1000

D_m = 0

#set ics
x = 0
z = 0
theta_deg = 0
theta = np.deg2rad(theta_deg)
x_dot = 0
z_dot = 0
theta_dot = 0

ics = (x, z, theta, x_dot, z_dot, theta_dot)

#set tspan
t_span = [0, 10000]

sweep_res = 20

control_vec = pd.Series([m_b, r_p, D_m])

res = state_transition(ics, control_vec, t_span)

print(res.status)
print(res.message)

t_res = res.t
res = res.y

print(len(t_res))
print(len(res[0,:]))


# # Create a 2x2 grid of plots
# fig, axs = plt.subplots(nrows=2, ncols=3, figsize=(8, 6), layout="constrained")

# fig.get_layout_engine().set(w_pad=0.15, h_pad=0.15, wspace=0.12, hspace=0.12)

# fig.suptitle("Ballast Mass Sweep Results", fontsize=16)

# axs[0,0].scatter(t_res, res[0,:])
# axs[0,0].set_xlabel("Time [sec]")
# axs[0,0].set_ylabel("Forward Position [m]")
# axs[0,0].set_title("Forward Position")

# axs[0,1].scatter(t_res, res[1,:])
# axs[0,1].set_xlabel("Time [sec]")
# axs[0,1].set_ylabel("Vertical Position [m]")
# axs[0,1].set_title("Vertical Position")

# axs[0,2].scatter(t_res, np.rad2deg(res[2,:])%360)
# axs[0,2].set_xlabel("Time [sec]")
# axs[0,2].set_ylabel("Angle [Deg]")
# axs[0,2].set_title("Angular Position")

# axs[1,0].scatter(t_res, res[3,:])
# axs[1,0].set_xlabel("Time [sec]")
# axs[1,0].set_ylabel("Forward Velocity [m/sec]")
# axs[1,0].set_title("Forward Velocity")

# axs[1,1].scatter(t_res, res[4,:])
# axs[1,1].set_xlabel("Time [sec]")
# axs[1,1].set_ylabel("Vertical Velocity [m/sec]")
# axs[1,1].set_title("Vertical Velocity")

# axs[1,2].scatter(t_res, np.rad2deg(res[5,:])%360)
# axs[1,2].set_xlabel("Time [sec]")
# axs[1,2].set_ylabel("Angular Velocity [deg/sec]")
# axs[1,2].set_title("Angular Velocity")

# plt.savefig("images/kinematic_plot.png", dpi=300, bbox_inches="tight")
# plt.show()

fig, axs = plt.subplots(nrows=2, ncols=3, figsize=(8, 6), layout="constrained")
fig.get_layout_engine().set(w_pad=0.15, h_pad=0.15, wspace=0.12, hspace=0.12)
fig.suptitle("Ballast Mass Sweep Results", fontsize=16)

MARKER_SIZE = 12

plots = [
    (res[0,:],                  "Forward Position [m]",        "Forward Position"),
    (res[1,:],                  "Vertical Position [m]",       "Vertical Position"),
    (np.rad2deg(res[2,:]),  "Angle [Deg]",                 "Angular Position"),
    (res[3,:],                  "Forward Velocity [m/sec]",    "Forward Velocity"),
    (res[4,:],                  "Vertical Velocity [m/sec]",   "Vertical Velocity"),
    (np.rad2deg(res[5,:]),  "Angular Velocity [deg/sec]",  "Angular Velocity"),
]

for ax, (y, ylabel, title) in zip(axs.flat, plots):
    ax.scatter(t_res, y, s=MARKER_SIZE)
    ax.set_xlabel("Time [sec]")
    ax.set_ylabel(ylabel)
    ax.set_title(title)

plt.savefig("images/kinematic_plot.png", dpi=300, bbox_inches="tight")
plt.show()