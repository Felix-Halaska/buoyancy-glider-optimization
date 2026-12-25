import scipy as sp
import numpy as np
import grama as gr
import pandas as pd
import matplotlib

from scipy.optimize import root

matplotlib.use("TkAgg")  # Or 'QtAgg' if you installed PyQt
import matplotlib.pyplot as plt

DF = gr.Intention()
pd.set_option('display.max_columns', None)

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

    # high number of restarts to attempt to see convergence on a global optimum
    restarts = 50

    # initialize the model with an objective function, decision variables, tracked outputs, and bounds for the decision variables
    md_steady = (
        gr.Model()
        >> gr.cp_vec_function(
            fun=glide_objective,
            var=["m_b", "r_p1"],
            out=["x_vel_max", "z_vel_max", "abs_vel_max", "theta", "root_success"],
        )
        >> gr.cp_bounds(
            # buoyancy range is specified, mass travel range is inferred from glide test data 
            m_b =(-250/1000, 250/1000),
            r_p1 = (-50e-3, 0e-3),
        )
    )

    # minimize the selected model output
    df_steady_opt = (
            md_steady
            >> gr.ev_min(
                out_min="z_vel_max",
                n_restart=restarts,
            )
        )

    # filter out failed results and reorganize the optimization output
    df_steady_opt = (
            df_steady_opt
            >> gr.tf_filter(DF.success==True)
            >> gr.tf_filter(DF.root_success==True)
            >> gr.tf_mutate(
                x_max = DF.x_vel_max * -1
            )
            >> gr.tf_mutate(
                abs_max = DF.abs_vel_max * -1
            )
            >> gr.tf_mutate(
                z_max = DF.z_vel_max * -1
            )
            >> gr.tf_arrange(DF.x_max, ascending=False)
        )

    # print the filtered optimization output and save it to a csv file
    print(df_steady_opt)
    df_steady_opt.to_csv("z_vel_optimization_results.csv", index=False)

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
            x_vel_max = -1 * x_vel,
            z_vel_max = -1 * z_vel,
            abs_vel_max = -1 * np.sqrt(x_vel**2 + z_vel**2),
            theta = theta,
            root_success = success,
        )


if __name__ == "__main__":
    main()