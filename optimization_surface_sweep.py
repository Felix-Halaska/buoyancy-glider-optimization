import numpy as np
import pandas as pd
import scipy as sp
import grama as gr

from scipy.optimize import root

DF = gr.Intention()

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

# sliding mass offsets
rp1_offset = 0.020299
r_p3 = -0.009411


def main():
    # sweep ranges for control inputs, opened up beyond their constraints
    m_b_vals = np.linspace(-300/1000, 300/1000, 100)
    r_p1_vals = np.linspace(-60e-3, 10e-3, 100)

    # actual constraint values, for plotting
    m_b_lower = -250/1000
    m_b_upper = 250/1000

    r_p1_lower = -50e-3
    r_p1_upper = 0e-3

    # control inputs for the two optimal solutions (from optimizer output file)
    m_b_opt_1 = -250/1000
    m_b_opt_2 = 250/1000
    r_p1_opt_1 = -0.015
    r_p1_opt_2 = -0.0265

    theta_opt_1 = 0.6575
    theta_opt_2 = -0.6575

    # model output optimal values (from optimizer output file)
    opt_1 = 0.5397
    opt_2 = 0.3995

    # empty dataframes for storing sweep data
    x_vel_mass_1 = pd.DataFrame()
    x_vel_mass_2 = pd.DataFrame()
    x_vel_pos_1 = pd.DataFrame()
    x_vel_pos_2 = pd.DataFrame()

    # parameter sweep for buoyancy mass
    for m_b in m_b_vals:
        # create control input dataframes
        control_input_1 = pd.DataFrame({'m_b':[m_b], 'r_p1':[r_p1_opt_1]})
        control_input_2 = pd.DataFrame({'m_b':[m_b], 'r_p1':[r_p1_opt_2]})

        # calculate model output and add to results dataframes
        x_vel_1 = glide_objective(control_input_1)
        x_vel_2 = glide_objective(control_input_2)

        x_vel_mass_1 = pd.concat([x_vel_mass_1, x_vel_1], ignore_index=True)
        x_vel_mass_2 = pd.concat([x_vel_mass_2, x_vel_2], ignore_index=True)

    print("Finished Mass Sweep")

    # parameter sweep for sliding mass position
    for r_p1 in r_p1_vals:
        # create control input dataframes
        control_input_1 = pd.DataFrame({'m_b':[m_b_opt_1], 'r_p1':[r_p1]})
        control_input_2 = pd.DataFrame({'m_b':[m_b_opt_2], 'r_p1':[r_p1]})

        # calculate model output and add results to dataframes
        x_vel_1 = glide_objective(control_input_1)
        x_vel_2 = glide_objective(control_input_2)

        x_vel_pos_1 = pd.concat([x_vel_pos_1, x_vel_1], ignore_index=True)
        x_vel_pos_2 = pd.concat([x_vel_pos_2, x_vel_2], ignore_index=True)

    print("Finished Position Sweep")

    # filter all results dataframes for solutions where the root-finding algorithm suceeded
    x_vel_mass_1= (
                x_vel_mass_1
                >> gr.tf_mutate(m_b=m_b_vals)
                >> gr.tf_filter(DF.root_success==True)
                )

    x_vel_mass_2 = (
                    x_vel_mass_2
                    >> gr.tf_mutate(m_b=m_b_vals)
                    >> gr.tf_filter(DF.root_success==True)
                    )

    x_vel_pos_1= (
                    x_vel_pos_1
                    >> gr.tf_mutate(r_p1=r_p1_vals)
                    >> gr.tf_filter(DF.root_success==True)
                    )
    
    x_vel_pos_2 = (
                    x_vel_pos_2
                    >> gr.tf_mutate(r_p1=r_p1_vals)
                    >> gr.tf_filter(DF.root_success==True)
                    )

    # line thickness for plotting
    thickness = 5

    # create buoyancy mass sweep plot
    plt.plot(x_vel_mass_1.m_b, x_vel_mass_1.x_vel_max, lw=thickness, zorder=1, label="Optimal Climb Mass Postion")
    plt.plot(x_vel_mass_2.m_b, x_vel_mass_2.x_vel_max, lw=thickness, zorder=1, label="Optimal Dive Mass Position")
    plt.scatter(m_b_opt_1, opt_1, marker="x", c="red", s=150, lw=4, zorder=3, label="Optimal Buoyancy Masses")
    plt.scatter(m_b_opt_2, opt_2, marker="x", c="red", s=150, lw=4, zorder=3)
    plt.axvline(x=m_b_lower, linestyle="--", linewidth=1.5, color='k', zorder=2, label="Slocum Buoyancy Mass Limits")
    plt.axvline(x=m_b_upper, linestyle="--", linewidth=1.5, color='k', zorder=2)
    plt.title("Horizontal Glide Velocity vs Buoyancy Mass")
    plt.xlabel("Buoyancy Mass [Kg]")
    plt.ylabel("Horizontal Velocity [m/s]")
    plt.legend()
    plt.savefig("images/buoyancy_sweep_results.png", dpi=300, bbox_inches="tight")
    plt.show()

    # creating sliding mass position sweep
    plt.plot(x_vel_pos_1.r_p1, x_vel_pos_1.x_vel_max, lw=thickness, zorder=1, label="Optimal Climb Buoyancy Mass")
    plt.plot(x_vel_pos_2.r_p1, x_vel_pos_2.x_vel_max, lw=thickness, zorder=1, label="Optimal Dive Buoyancy Mass")
    plt.scatter(r_p1_opt_1, opt_1, marker="x", c="red", s=150, lw=4, zorder=3, label="Optimal Sliding Mass Position")
    plt.scatter(r_p1_opt_2, opt_2, marker="x", c="red", s=150, lw=4, zorder=3)
    plt.axvline(x=r_p1_lower, linestyle="--", linewidth=1.5, color='k', zorder=2, label="Optimizer Mass Position Limits")
    plt.axvline(x=r_p1_upper, linestyle="--", linewidth=1.5, color='k', zorder=2)
    plt.title("Horizontal Glide Velocity vs Sliding Mass Position")
    plt.xlabel("Sliding Mass Position [m]")
    plt.ylabel("Horizontal Velocity [m/s]")
    plt.legend()
    plt.savefig("images/sliding_mass_sweep_results.png", dpi=300, bbox_inches="tight")
    plt.show()

    # creating theta over both sweeps
    plt.plot(np.rad2deg(x_vel_pos_1.theta), x_vel_pos_1.x_vel_max, lw=thickness, zorder=1, label="Climb Surface")
    plt.plot(np.rad2deg(x_vel_pos_2.theta), x_vel_pos_2.x_vel_max, lw=thickness, zorder=1, label="Dive Surface")
    plt.scatter(np.rad2deg(theta_opt_1), opt_1, marker="x", c="red", s=150, lw=4, zorder=3, label="Optimal Pitch Angles")
    plt.scatter(np.rad2deg(theta_opt_2), opt_2, marker="x", c="red", s=150, lw=4, zorder=3)
    plt.title("Horizontal Glide Velocity vs Pitch Angle")
    plt.xlabel("Pitch Angle [deg]")
    plt.ylabel("Horizontal Velocity [m/s]")
    plt.legend()
    plt.savefig("images/pitch_angle_sweep_results.png", dpi=300, bbox_inches="tight")
    plt.show()

def glide_objective(controls):
    """Objective function for the model to optimize
    Args:
        controls(dataframe): list of values for the control inputs (buoyancy mass and sliding mass position)
    Returns:
        (dataframe): dataframe containing the model output variables
    
    """

    # extract control inputs
    m_b = controls.m_b.squeeze() 
    r_p1 = controls.r_p1.squeeze()

    def equilibrium_func(state):
        """Calculate the force and moment residual
        Args:
            state(list): list of values for the glide state variables (body frame velocities and pitch angle)
        Returns:
            (list): list of force and moment residuals
        """
    
        v1,v3,theta = state

        # sliding mass offsets
        rp1_offset = 0.020299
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

        return [v1_ret, v3_ret, theta_ret]

    # set root-finder success status variable to true
    success = True

    # find the glide state corresponding to the control inputs using root finding
    equil_state = root(equilibrium_func, x0=[0.2, 0.01, 0], method='hybr')
    
    # unpack glide state variables
    v1 = equil_state.x[0]
    v3 = equil_state.x[1]
    theta = equil_state.x[2]

    # transform glide state variables into the world frame
    x_vel = v1*np.cos(theta) + v3*np.sin(theta)
    z_vel = -v1*np.sin(theta) + v3*np.cos(theta)

    # if the root finder fails to converge set the status to false
    if equil_state.success == False:
        success = False
        #print("Root Finder Failed to Converge")
        # print("Success:", equil_state.success)
        # print("Message:", equil_state.message)
        # print("Solution:", equil_state.x)
        # print("Residuals:", equilibrium_func(equil_state.x))

    # return the inverse of velocities (since optimizer minimizes) along with pitch angle and root-finder status
    return gr.df_make(
            x_vel_max = x_vel,
            theta = theta,
            root_success = success,
        )


if __name__ == "__main__":
    main()