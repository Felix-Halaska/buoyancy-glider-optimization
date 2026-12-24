import numpy as np
from scipy.optimize import minimize, root

import matplotlib

matplotlib.use("TkAgg")  # Or 'QtAgg' if you installed PyQt
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D


# constants

# aerodynamic constants
rho = 1000  # kg/m**3
A = 0.0355  # m**2
g = 9.81  # m/s**2

# vehicle constants
m_bar = 9.1
r_b = 0

# added mass moment terms from j.g. graver (2003)
mf1 = 1  # 1
mf3 = 2  # 2

# glide test case data
theta_list = [np.radians(-22.77), np.radians(23.74), np.radians(-25.78), np.radians(24.03)]
aoa_list = [np.radians(2.7), np.radians(-2.9), np.radians(2.3), np.radians(-2.9)]
V_list = [0.388, 0.499, 0.425, 0.503]
z_dot_list = [0.168, -0.224, 0.200, -0.228]
r_p1_list = [-0.024, -0.018, -0.023, -0.018]
m_b_list = [244.4/1000, -237.3/1000, 247.7/1000, -237.5/1000]

def main():
    x_end = []
    z_end = []

    end_time = 300

    # calculate the end position of each glide using provided parameters
    for i, theta in enumerate(theta_list):
        x_dot = np.sqrt(V_list[i]**2 - z_dot_list[i]**2)
        x_end.append(x_dot*end_time)
        z_end.append(z_dot_list[i]*end_time)

    # Create a grid of plots showing each glide individually
    fig, axs = plt.subplots(nrows=2, ncols=2, figsize=(8, 6), layout="constrained")
    fig.get_layout_engine().set(w_pad=0.15, h_pad=0.15, wspace=0.12, hspace=0.12)
    fig.suptitle("Theoretical Glide Paths", fontsize=16)

    axs[0,0].plot([0,x_end[0]], [0,-1*z_end[0]], linewidth=4)
    axs[0,0].set_xlabel("Horizontal Position [m]")
    axs[0,0].set_ylabel("Depth [m]")
    axs[0,0].set_title("Glide 1")

    axs[0,1].plot([0,x_end[1]], [0,-1*z_end[1]], linewidth=4)
    axs[0,1].set_xlabel("Horizontal Position [m]")
    axs[0,1].set_ylabel("Depth [m]")
    axs[0,1].set_title("Glide 2")


    axs[1,0].plot([0,x_end[2]], [0,-1*z_end[2]], linewidth=4)
    axs[1,0].set_xlabel("Horizontal Position [m]")
    axs[1,0].set_ylabel("Depth [m]")
    axs[1,0].set_title("Glide 3")

    axs[1,1].plot([0,x_end[3]], [0,-1*z_end[3]], linewidth=4)
    axs[1,1].set_xlabel("Horizontal Position [m]")
    axs[1,1].set_ylabel("Depth [m]")
    axs[1,1].set_title("Glide 4")
    plt.savefig("images/validation_dives_only_individual.png", dpi=300, bbox_inches="tight")
    plt.show()

    # create a plot of all theoretical glides chained together
    x_pos = np.concatenate(([0], np.cumsum(x_end)))
    z_pos = -np.concatenate(([0], np.cumsum(z_end)))

    colors = plt.cm.Accent(np.linspace(0, 1, len(x_end)))
    for i in range(len(x_end)):
        plt.plot(x_pos[i:i+2], z_pos[i:i+2],
                color=colors[i], linewidth=3)
        
    plt.xlabel("Horizontal Position [m]")
    plt.ylabel("Depth [m]")
    plt.title("True Glide Paths")
    plt.legend(["Glide 1", "Glide 2", "Glide 3", "Glide 4"])
    plt.savefig("images/validation_dives_only_chained.png", dpi=300, bbox_inches="tight")
    plt.show()

    # calculate glide parameters for fit eoms using provided control inputs
    x_dot_sols = []
    z_dot_sols = []
    theta_sols = []

    for ind, m_b in enumerate(m_b_list):
        # find the equilibrium state with the lowest residual
        equil_state = root(equilibrium_func, x0=[0.2, 0.01, 0], args=(m_b_list[ind], r_p1_list[ind]), method='hybr')

        # print root finder stats if it fails to converge
        if equil_state.success == False:
            print("Success:", equil_state.success)
            print("Message:", equil_state.message)
            print("Solution:", equil_state.x)
            print("Residuals:", equilibrium_func(equil_state.x, m_b_list[ind], r_p1_list[ind]))

        # extract the glide parameters from the equilibrium state
        V = np.sqrt(equil_state.x[0]**2 + equil_state.x[1]**2)
        theta = equil_state.x[2]
        aoa = np.arctan2(equil_state.x[1],equil_state.x[0])
        depth_rate = -V*np.sin(theta-aoa)
        glide_rate = np.sqrt(V**2 - depth_rate**2)

        # add glide parameters to their respective arrays
        x_dot_sols.append(glide_rate)
        z_dot_sols.append(depth_rate)
        theta_sols.append(theta)

    # calculate glide endpoints
    x_end_calc = []
    z_end_calc = []

    for i, theta in enumerate(theta_sols):
        x_end_calc.append(x_dot_sols[i]*end_time)
        z_end_calc.append(z_dot_sols[i]*end_time)

    # create a grid of plots for each glide overlaying the calculated glide paths over the theoretical
    fig, axs = plt.subplots(nrows=2, ncols=2, figsize=(8, 6), layout="constrained")
    fig.get_layout_engine().set(w_pad=0.15, h_pad=0.15, wspace=0.12, hspace=0.12)
    fig.suptitle("Theoretical and Calculated Glide Paths", fontsize=16)

    axs[0,0].plot([0,x_end[0]], [0,-1*z_end[0]], linewidth=4, linestyle="-")
    axs[0,0].plot([0,x_end_calc[0]], [0,-1*z_end_calc[0]], linewidth=4, linestyle="--")
    axs[0,0].set_xlabel("Horizontal Position [m]")
    axs[0,0].set_ylabel("Depth [m]")
    axs[0,0].set_title("Glide 1")
    axs[0,0].legend(["Theoretical", "Calculated"])

    axs[0,1].plot([0,x_end[1]], [0,-1*z_end[1]], linewidth=4, linestyle="-")
    axs[0,1].plot([0,x_end_calc[1]], [0,-1*z_end_calc[1]], linewidth=4, linestyle="--")
    axs[0,1].set_xlabel("Horizontal Position [m]")
    axs[0,1].set_ylabel("Depth [m]")
    axs[0,1].set_title("Glide 2")
    axs[0,1].legend(["Theoretical", "Calculated"])

    axs[1,0].plot([0,x_end[2]], [0,-1*z_end[2]], linewidth=4, linestyle="-")
    axs[1,0].plot([0,x_end_calc[2]], [0,-1*z_end_calc[2]], linewidth=4, linestyle="--")
    axs[1,0].set_xlabel("Horizontal Position [m]")
    axs[1,0].set_ylabel("Depth [m]")
    axs[1,0].set_title("Glide 3")
    axs[1,0].legend(["Theoretical", "Calculated"])

    axs[1,1].plot([0,x_end[3]], [0,-1*z_end[3]], linewidth=4, linestyle="-")
    axs[1,1].plot([0,x_end_calc[3]], [0,-1*z_end_calc[3]], linewidth=4, linestyle="--")
    axs[1,1].set_xlabel("Horizontal Position [m]")
    axs[1,1].set_ylabel("Depth [m]")
    axs[1,1].set_title("Glide 4")
    axs[1,1].legend(["Theoretical", "Calculated"])
    plt.savefig("images/validation_dives_comparison_individual.png", dpi=300, bbox_inches="tight")
    plt.show()
    
    # create a plot with all glide paths chained together, also overlaying calculated and theoretical paths
    x_pos_calc = np.concatenate(([0], np.cumsum(x_end_calc)))
    z_pos_calc = -np.concatenate(([0], np.cumsum(z_end_calc)))

    colors = plt.cm.Accent(np.linspace(0, 1, len(x_end_calc)))

    for i in range(len(x_end_calc)):
        plt.plot(x_pos[i:i+2], z_pos[i:i+2],
                color=colors[i], linewidth=3, linestyle="-")

        plt.plot(x_pos_calc[i:i+2], z_pos_calc[i:i+2],
                color=colors[i], linewidth=3, linestyle="--")

    # Legend handles
    legend_handles = []

    # Glide colors
    for i in range(len(x_end_calc)):
        legend_handles.append(
            Line2D([0], [0], color=colors[i], linewidth=3,
                label=f"Glide {i+1}")
        )

    # Line styles
    legend_handles.extend([
        Line2D([0], [0], color="black", linewidth=3,
            linestyle="-", label="Theoretical"),
        Line2D([0], [0], color="black", linewidth=3,
            linestyle="--", label="Calculated")
    ])

    plt.xlabel("Horizontal Position [m]")
    plt.ylabel("Depth [m]")
    plt.title("Theoretical and Calculated Glide Paths")
    plt.legend(handles=legend_handles, ncol=2, title="Trajectory Legend")

    plt.savefig("images/validation_dives_comparison_chained.png",
                dpi=300, bbox_inches="tight")
    plt.show()

    # calculate the error accumulated over each individual glide 
    end_pos = np.array([x_end, z_end])
    end_pos_calc = np.array([x_end_calc, z_end_calc])

    errors = np.linalg.norm(end_pos - end_pos_calc, axis=0)
    print("Errors =", errors)

    origin = np.zeros((2,4))
    length = np.linalg.norm(end_pos - origin, axis=0)
    percent_errors = errors/length
    print("Percent Errors =", percent_errors)

    # calculate the accumulated error over all paths combined
    final_pos_calc = np.array([x_pos_calc,z_pos_calc])
    final_pos = np.array([x_pos,z_pos])

    final_dist = np.linalg.norm(final_pos[:,-1] - final_pos_calc[:,-1])

    print("Total Error =", final_dist)

    diffs = np.diff(final_pos, axis=1)
    segment_distances = np.linalg.norm(diffs, axis=0)
    cumulative_distance = np.cumsum(segment_distances)
    total_distance = cumulative_distance[-1]

    print("Total Distance =", total_distance)
    print("Percent Error =",final_dist/total_distance)


def equilibrium_func(state, m_b, r_p1):
    """Calculate the force and moment residuals given glide parameters and control inputs
    Args: 
        state(list): list of values for v1, v3, and theta
        m_b(float): value for the buoyancy mass
        r_p1(float): value for the sliding mass position
    Returns:
        list: list of force and moment residuals for the given state and control inputs
    """

    v1,v3,theta = state

    # sliding mass offsets
    rp1_offset = 0.020299
    # rp1_offset = 0.0196

    r_p3 = -0.009411

    # control input calculation
    r_p1_corr = r_p1 + rp1_offset
    m0 = m_b - 0.073

    # calculate AoA and speed
    aoa = np.arctan2(v3,v1)
    V = np.sqrt(v1**2 + v3**2)

    # calculate hydrodynamic constants
    C_d = 0.214 + 32.3*aoa**2
    C_l = 11.76*aoa + 4.6*aoa*np.abs(aoa)
    C_m = 0.63*aoa

    # calculate hydrodynamic forces/moment
    D = 0.5*rho*C_d*A*V**2
    L = 0.5*rho*C_l*A*V**2
    M_dl = 0.5*rho*C_m*A*V**2

    # calculate force/moment residuals
    v1_ret = L*np.sin(aoa) - D*np.cos(aoa) - m0*g*np.sin(theta)
    v3_ret = L*np.cos(aoa) + D*np.sin(aoa) - m0*g*np.cos(theta)
    theta_ret = (mf3-mf1)*v1*v3 - m_bar*g*(r_p1_corr*np.cos(theta) + r_p3*np.sin(theta)) - m_b*g*r_b*np.cos(theta) + M_dl

    # Characteristic force and moment scales
    m0 = m_b - 0.073
    force_scale = max(abs(m0 * g), 1.0)
    moment_scale = m_bar * g * 0.02

    return [v1_ret/force_scale, v3_ret/force_scale, theta_ret*100]


if __name__ == "__main__":
    main()