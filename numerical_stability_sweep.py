# import grama as gr
import pandas as pd
import numpy as np
from scipy.integrate import solve_ivp
import matplotlib

matplotlib.use("TkAgg")  # Or 'QtAgg' if you installed PyQt
import matplotlib.pyplot as plt

from modeling_helper_funcs import state_transition, slocum_eoms


def state_transition(
    init_cond: tuple[float, float, float, float, float, float],
    input_vec: pd.Series,
    t_span,
):

    # grab constant control inputs
    m_b = input_vec[0]
    r_p = input_vec[1]

    control_inputs = (m_b, r_p)

    state = solve_ivp(
        slocum_eoms,
        [t_span[0], t_span[-1]],
        init_cond,
        method="Radau",
        args=control_inputs,
        dense_output=True,
    )

    return state


def slocum_eoms(t_span, states, m_b, r_p):

    # grab previous states
    x, z, theta, x_dot, z_dot, theta_dot = states

    # theta wrapping to [0,2pi]
    theta = theta % (2 * np.pi)

    # aerodynamic constants
    rho = 1000  # kg/m**3
    A = 0.0355  # m**2
    g = 9.81  # m/s**2

    # vehicle constants
    m_hull = 50
    m_bar = 9.1
    m = m_hull + m_bar
    r_b = 0
    r_hull_x = 1.5
    r_hull_z = 0.3
    I_x = np.pi * r_hull_x * r_hull_z**3 / 4
    I_y = np.pi * r_hull_z * r_hull_x**3 / 4

    # calculate mass of vehicle and net buoyancy
    m_v = m_hull + m_b + m_bar
    m0 = m_v - m

    # added mass moment terms from j.g. graver (2003)
    m_f1 = 1
    m_f3 = 2

    # velocity frame transformations
    v1 = -z_dot * np.sin(theta) + x_dot * np.cos(theta)
    v3 = x_dot * np.sin(theta) + z_dot * np.cos(theta)

    V = np.sqrt(v1**2 + v3**2)

    # calculate angle of attack and glide angle (epsilon)
    aoa = np.arctan2(v3, v1)

    # V = abs(z_dot/(np.sin(theta - aoa)))

    epsilon = theta - aoa

    # fit aerodynamic coefficients from j.g. graver 2003
    c_d = 0.214 * aoa + 32.3 * aoa**2
    c_l = 11.76 * aoa + 4.6 * aoa * abs(aoa)
    c_m = 0.63 * aoa

    # calculate forces
    L = 0.5 * rho * c_l * A * V**2
    D = 0.5 * rho * c_d * A * V**2
    M_dl = 0.5 * rho * c_m * A * V**2

    # calculate accelerations
    # e1_ddot = (L * np.sin(aoa) - D * np.cos(aoa) - m0 * g * np.sin(theta)) / m_v
    # e3_ddot = (L * np.cos(aoa) + D * np.sin(aoa) - m0 * g * np.cos(theta)) / m_v

    e1_ddot = (L * np.sin(aoa) - D * np.cos(aoa) - m0 * g * np.sin(theta))
    e3_ddot = (-L * np.cos(aoa) - D * np.sin(aoa) + m0 * g * np.cos(theta))
    theta_ddot = (
        (m_f3 - m_f1) * v1 * v3
        - m_bar * g * (r_p * np.cos(theta))
        - m_b * g * (r_b * np.cos(theta))
        + M_dl
    )  # TODO: divide by proper inertial term

    x_ddot = e1_ddot * np.cos(theta) + e3_ddot * np.sin(theta)
    z_ddot = -e1_ddot * np.sin(theta) + e3_ddot * np.cos(theta)

    return [x_dot, z_dot, theta_dot, x_ddot, z_ddot, theta_ddot]


v_b = 0
m_b = v_b * 1000
r_p = 0

control_vec = pd.Series([m_b, r_p])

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
