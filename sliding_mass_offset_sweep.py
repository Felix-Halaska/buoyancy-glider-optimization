import numpy as np
from scipy.optimize import minimize
import matplotlib

matplotlib.use("TkAgg")  # Or 'QtAgg' if you installed PyQt
import matplotlib.pyplot as plt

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
r_p1_list = [-0.024, -0.018, -0.023, -0.018]
m_b_list = [244.4/1000, -237.3/1000, 247.7/1000, -237.5/1000]

def main():

    v1_res = []
    v3_res = []
    theta_res = []

    # basic sliding mass configuration
    r_p3 = 0
    rp1_offset = 0

    for i, theta in enumerate(theta_list):
            # grab correct control input
            r_p1 = r_p1_list[i]
            m_b = m_b_list[i]

            # grab correct derived property
            aoa = aoa_list[i]
            V = V_list[i]

            # Reconstruct body-frame velocities
            v1 = V * np.cos(aoa)
            v3 = V * np.sin(aoa)

            # calc residual
            result = equilibrium_func([v1, v3, theta], [m_b, r_p1], [rp1_offset, r_p3])

            # store residual
            v1_res.append(result[0])
            v3_res.append(result[1])
            theta_res.append(result[2])

    r_p3_list = np.linspace(-0.05, 0, 100)
    offset_table = []

    for r_p3 in r_p3_list:
        rp1_offset_list = calc_residuals(r_p3)
        offset_table.append(rp1_offset_list)

    offset_table = np.array(offset_table)

    offset_std = np.std(offset_table, axis=1)

    objective = minimize(residual_wrapper, x0=0)
    print(objective)
    
    r_p3 = objective.x
    rp1_offsets = calc_residuals(r_p3)
    rp1_offset = np.mean(rp1_offsets)

    print("Optimal r_p3 =", r_p3)
    print("Optimal r_p1 offset =", rp1_offset)
    print("Individual Optimal r_p1 offsets =", rp1_offsets)

    plt.plot(r_p3_list, offset_table[:,0], linestyle='-.', linewidth=3, color='blue', alpha=1, label="Glide 1: Dive")
    plt.plot(r_p3_list, offset_table[:,1], linestyle='-.', linewidth=3, color='red', alpha=1, label="Glide 2: Climb")
    plt.plot(r_p3_list, offset_table[:,2], linestyle='-.', linewidth=3, color='green', alpha=1, label="Glide 3: Dive")
    plt.plot(r_p3_list, offset_table[:,3], linestyle='-.', linewidth=3, color='orange', alpha=1, label="Glide 4: Climb")
    plt.axvline(x=objective.x, linestyle="--", linewidth=1.5, color='k', label="Optimal Displacement")
    plt.xlabel("Vertical Sliding Mass Offset [m]")
    plt.ylabel("Moment Residual [Nm]")
    plt.title("Moment Residual for Vertical Sliding Mass Offsets")
    plt.legend()
    plt.savefig("images/moment_residual_sweep.png", dpi=300, bbox_inches="tight")
    plt.show()


    plt.plot(r_p3_list, offset_std, linewidth=5, zorder=1, color='black', label="Residual SD")
    plt.scatter(objective.x, objective.fun, s=75, zorder=2, color='red', label="Optimal Displacement")
    plt.xlabel("Vertical Sliding Mass Offset [m]")
    plt.ylabel("Standard Deviation of Moment Residual [~]")
    plt.title("Standard Deviation for Vertical Sliding Mass Offsets")
    plt.legend()
    plt.savefig("images/moment_residual_std_sweep.png", dpi=300, bbox_inches="tight")
    plt.show()



def residual_wrapper(r_p3):
    """Function to wrap the calc_residuals function for optimizing
    Args:
        r_p3(float): value of the e3 sliding mass offset
    Returns:
        float: the standard deviation of the moment residuals across all glide test data
    """
    rp1_offset_list = calc_residuals(r_p3)
    offset_std = np.std(rp1_offset_list)

    return offset_std

def calc_residuals(r_p3):
    """Function to calculate the moment residuals for all glide test data
    Args:
        r_p3(float): value of the e3 sliding mass offset
    Returns:
        list: list of moment residuals for all glide test cases
    """
    rp1_offset_list = []

    for i, theta in enumerate(theta_list):
        # grab correct control input
        r_p1 = r_p1_list[i]
        m_b = m_b_list[i]

        # grab correct derived property
        aoa = aoa_list[i]
        V = V_list[i]

        # Reconstruct body-frame velocities
        v1 = V * np.cos(aoa)
        v3 = V * np.sin(aoa)

        # calc residual
        result = equilibrium_func([v1, v3, theta], [m_b, r_p1], [0, r_p3])

        moment_res = result[2]
        rp1_offset = moment_res/(m_bar * g * np.cos(theta))

        rp1_offset_list.append(rp1_offset)

    return rp1_offset_list

def equilibrium_func(state, control, offset):
        """Calculate the force and moment residuals for different glide test cases while varying the sliding mass offset
        Args:
            state(list): list of values for the glide parameters (body frame velocities and pitch angle)
            control(list): list of values for control inputs (buoyancy mass and sliding mass position)
            offset(list): list of values for the sliding mass offsets (in each of the body frame directions)
        Returns:
            (list): list of force and moment residuals
        """

        # unpack test states, controls, and offsets
        v1,v3,theta = state
        m_b, r_p1 = control
        rp1_offset, r_p3 = offset

        # control input calculation
        r_p1 = r_p1 + rp1_offset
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
        theta_ret = (mf3-mf1)*v1*v3 - m_bar*g*(r_p1*np.cos(theta) + r_p3*np.sin(theta)) - m_b*g*r_b*np.cos(theta) + M_dl

        return [v1_ret, v3_ret, theta_ret]


if __name__ == "__main__":
    main()