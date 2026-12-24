# import grama as gr
import pandas as pd
import numpy as np
from scipy.integrate import solve_ivp
import matplotlib

matplotlib.use("TkAgg")  # Or 'QtAgg' if you installed PyQt
import matplotlib.pyplot as plt

from modeling_helper_funcs import state_transition, slocum_eoms

# control vector
v_b = 0
m_b = v_b * 1000
r_p = 0
control_vec = pd.Series([m_b, r_p])

# initial conditions
x = 0
z = 0
theta_deg = 0
theta = np.deg2rad(theta_deg)
x_dot = 0.1
z_dot = 0.1
theta_dot = 0

ics = (x, z, theta, x_dot, z_dot, theta_dot)

t_span = [0, 100]

# glide_path = state_transition(ics, control_vec, t_span)

# print(glide_path)

# t_res = glide_path.t
# state_res = glide_path.y
# integration_res = glide_path.status

sweep_with_hold = np.asarray(
    [
        np.linspace(-1.0, +1.0, 20),
        np.zeros(20),
    ]
).T
print(sweep_with_hold)


def integration_stability_parameter_sweep(hold_cv):
    res_sweep = []
    sweep_vals = []
    if hold_cv:  # hold buoyancy mass (1)
        sweep_vals = np.flip(sweep_with_hold)
    else:  # hold battery position (0)
        sweep_vals = sweep_with_hold
    print(sweep_vals)
    for c_v in sweep_vals:
        print(f"c_v: {c_v}")
        res = state_transition(ics, c_v, t_span)
        res_sweep.append(res.status)
    return res_sweep


print("Holding battery position")
res_sweep = integration_stability_parameter_sweep(0)
print(sweep_with_hold[0].shape)
print(np.asarray(res_sweep).shape)
plt.scatter(sweep_with_hold.T[0], res_sweep)
plt.xlabel("Buoyancy Mass")
plt.ylabel("Numerical Stability")
plt.title("Parameter Sweep Across Buoyancy Mass Input (Battery Position Held)")
plt.show()

print("Holding buoyancy mass")
res_sweep = integration_stability_parameter_sweep(1)
plt.scatter(sweep_with_hold.T[0], res_sweep)
plt.xlabel("Batter Position [m]")
plt.ylabel("Numerical Stability")
plt.title("Parameter Sweep Across Battery Position Input (Buoyancy Mass Held)")
plt.show()

# print(t_res)

# print(state_res[0,:])
# print(state_res[1,:])

# plt.scatter(state_res[0, :], state_res[1, :])
# plt.xlabel("X Position")
# plt.ylabel("Z Position")
# plt.title("Steady Control Input Glide Path")
# plt.show()

# plt.scatter(t_res, state_res[3, :])
# plt.scatter(t_res, state_res[4, :])
# plt.xlabel("Time")
# plt.ylabel("Velocity")
# plt.title("Steady Control Input Glide Path")
# plt.show()
