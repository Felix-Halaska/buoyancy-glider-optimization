import grama as gr
import pandas as pd
import numpy as np
from modeling_helper_funcs import state_transition, inertial_balance_state_transition

# grama variable vectors
decision = ["m_I_diff"]  # difference in added inertial masses
objectives = ["T_e"]  # expected final theta value


def average_theta_convergence(added_mass_diff):
    """
    Vectorized function to calculate the average heading of the glider near the end of its path given a certain inertial mass difference and zero-valued control inputs.

    Args:


    Returns:

    """
    # perform state transition
    t_span = [0, 1000]
    initial_conditions = (0, 0, 0, 0, 0.1, 0)  # small positive z velocity
    result = inertial_balance_state_transition(
        initial_conditions,
        added_mass_diff,
        t_span,
    )

    # retrieve theta values
    res_heading = result.y[2, :]

    # average for N points from the end and return
    N = 100
    return np.mean(res_heading[-N:-1])


# define the deterministic dynamics model
md_glider_balancing = (
    # name model
    gr.Model("Underwater Glider Dynamics for Added Mass Balancing")
    # state transition kinematics
    >> gr.cp_vec_function(
        fun=lambda df: gr.df_make(T_e=average_theta_convergence(df.m_I_diff)),
        var=decision,
        out=objectives,
    )
    # constrain added mass values
    >> gr.cp_bounds(m_I_diff=(-100.0, +100.0))
)

# optimize the model
df_single_out: pd.DataFrame = md_glider_balancing >> gr.ev_min(
    out_min="T_e",
    n_restart=5,
)
opt_val_D = df_single_out["D_mean"].min()

print(df_single_out)
