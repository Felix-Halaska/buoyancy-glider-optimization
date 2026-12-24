import numpy as np

### file to play with steady state equations of motion and compare results to the glide test data from J. Graver (2005)

# select glide test
glide = 4

if glide == 3:
    # Published Glide 3 measurements
    theta = np.radians(-25.78)
    aoa = np.radians(2.3)
    V = 0.425

    r_p1 = -0.023
    m_b = 247.7/1000

elif glide == 2:
    # Published Glide 2 measurements
    theta = np.radians(23.74)
    aoa = np.radians(-2.9)
    V = 0.499

    r_p1 = -0.018
    m_b = -237.3/1000

elif glide == 1:
    # Published Glide 1 measurements
    theta = np.radians(-22.77)
    aoa = np.radians(2.7)
    V = 0.388

    r_p1 = -0.024
    m_b = 244.4/1000    

elif glide == 4:
    # Published Glide 4 measurements
    theta = np.radians(24.03)
    aoa = np.radians(-2.9)
    V = 0.503

    r_p1 = -0.018
    m_b = -237.5/1000     

# Reconstruct body-frame velocities
v1 = V * np.cos(aoa)
v3 = V * np.sin(aoa)


# aerodynamic constants
rho = 1000  # kg/m**3
A = 0.0355  # m**2
g = 9.81  # m/s**2


# vehicle constants
# m_hull = 50
m_bar = 9.1
r_p3 = 0
rp1_offset = 0.025
r_b = 0

# added mass moment terms from j.g. graver (2003)
mf1 = 1  # 1
mf3 = 2  # 2

r_p1 = r_p1 + rp1_offset

m0 = m_b - 0.073

def equilibrium_func(state):
        """Calculate force and moment residuals
        Args:
            state(list): list of glide state variables (body frame velocities and pitch angle)
        Returns:
            (list): force and moment residuals
        """
        # unpack the glide state variables
        v1,v3,theta = state

        # calculate and print the calculated glide data
        aoa = np.arctan2(v3,v1)
        print("AoA:",np.rad2deg(aoa))

        V = np.sqrt(v1**2 + v3**2)
        print("Speed:",V)

        C_d = 0.214 + 32.3*aoa**2
        print("Cd:", C_d)

        # calculate hydrodynamic forces and moments
        C_l = 11.76*aoa + 4.6*aoa*np.abs(aoa)
        C_m = 0.63*aoa

        D = 0.5*rho*C_d*A*V**2
        L = 0.5*rho*C_l*A*V**2
        M_dl = 0.5*rho*C_m*A*V**2

        # calculate force and moment residuals
        v1_ret = L*np.sin(aoa) - D*np.cos(aoa) - m0*g*np.sin(theta)
        v3_ret = L*np.cos(aoa) + D*np.sin(aoa) - m0*g*np.cos(theta)
        theta_ret = (mf3-mf1)*v1*v3 - m_bar*g*(r_p1*np.cos(theta) + r_p3*np.sin(theta)) - m_b*g*r_b*np.cos(theta) + M_dl

        return [v1_ret, v3_ret, theta_ret]

# Evaluate equilibrium equations
results = equilibrium_func([v1, v3, theta])

# print true glide state variables and the residuals for the provided state variables
print("Expected v1:", v1)
print("Expected v3:", v3)
print("Expected theta:", theta)
print("Equilibrium residuals:", results)


