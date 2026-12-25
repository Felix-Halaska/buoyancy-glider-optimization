import numpy as np
import pandas as pd
import matplotlib

matplotlib.use("TkAgg")  # Or 'QtAgg' if you installed PyQt
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

# import optimization data
df = pd.read_csv("x_vel_optimization_results.csv")

# find the simple global optimum
optimal_sol = df.head(1)

# create buoyancy mass plot
plt.scatter(df.m_b, df.x_max, alpha=0.3, s=200, c="black")
plt.scatter(optimal_sol.m_b, optimal_sol.x_max, marker="x", c="red", s=100, lw=2.5)
plt.xlabel("Buoyancy Mass $m_b$ [Kg]")
plt.ylabel("Forward Velocity [m/s]")
plt.title("Maximum Forward Glide Velocity due to Buoyancy Mass")
plt.legend(["Optimal Configurations", "Global Optimum"])
plt.savefig("images/buoyancy_results.png", dpi=300, bbox_inches="tight")
plt.show()

# create sliding mass position plot
plt.scatter(df.r_p1, df.x_max, alpha=0.3, s=200, c="black")
plt.scatter(optimal_sol.r_p1, optimal_sol.x_max, marker="x", c="red", s=100, lw=2.5)
plt.xlabel("Sliding Mass Displacement $r_{p_1}$ [m]")
plt.ylabel("Forward Velocity [m/s]")
plt.title("Maximum Forward Glide Velocity due to Sliding Mass Displacement")
plt.legend(["Optimal Configurations", "Global Optimum"])
plt.savefig("images/sliding_mass_results.png", dpi=300, bbox_inches="tight")
plt.show()

# create pitch angle plot
plt.scatter(df.theta, df.x_max, alpha=0.3, s=200, c="black")
plt.scatter(optimal_sol.theta, optimal_sol.x_max, marker="x", c="red", s=100, lw=2.5)
plt.xlabel(r"Pitch Angle [$\theta$]")
plt.ylabel("Forward Velocity [m/s]")
plt.title("Maximum Forward Glide Velocity vs Pitch Angle")
plt.legend(["Optimal Configurations", "Global Optimum"])
plt.savefig("images/pitch_angle_results.png", dpi=300, bbox_inches="tight")
plt.show()

# create depth rate plot
plt.scatter(df.z_max, df.x_max, alpha=0.3, s=200, c="black")
plt.scatter(optimal_sol.z_max, optimal_sol.x_max, marker="x", c="red", s=100, lw=2.5)
plt.xlabel("Depth Rate [m/s]")
plt.ylabel("Forward Velocity [m/s]")
plt.title("Maximum Forward Glide Velocity vs Depth Rate")
plt.legend(["Optimal Configurations", "Global Optimum"])
plt.savefig("images/depth_rate_results.png", dpi=300, bbox_inches="tight")
plt.show()
