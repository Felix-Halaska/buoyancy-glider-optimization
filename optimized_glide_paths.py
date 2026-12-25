import numpy as np
import matplotlib

matplotlib.use("TkAgg")  # Or 'QtAgg' if you installed PyQt
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

# glide states from test glides
V_list = [0.388, 0.499, 0.425, 0.503]
z_dot_list = [0.168, -0.224, 0.200, -0.228]


x_end = []
z_end = []

end_time = 300

# calculate the end position of each test glide using provided parameters
for i, V in enumerate(V_list):
    x_dot = np.sqrt(V_list[i]**2 - z_dot_list[i]**2)
    x_end.append(x_dot*end_time)
    z_end.append(z_dot_list[i]*end_time)

# optimal glide states (from optimizer output file)
optimal_climb_x_vel = 0.5397
optimal_climb_z_vel = -0.4380

optimal_dive_x_vel = 0.3995
optimal_dive_z_vel = 0.3242

# calculate the end position for climbs and glides
optimal_dive_x_end = optimal_dive_x_vel*end_time
optimal_dive_z_end = optimal_dive_z_vel*end_time

optimal_climb_x_end = optimal_climb_x_vel*end_time
optimal_climb_z_end = optimal_climb_z_vel*end_time

# Create a grid of plots showing each glide comparison individually
fig, axs = plt.subplots(nrows=2, ncols=2, figsize=(8, 6), layout="constrained")
fig.get_layout_engine().set(w_pad=0.15, h_pad=0.15, wspace=0.12, hspace=0.12)
fig.suptitle("Optimized Glide Paths", fontsize=16)

axs[0,0].plot([0,x_end[0]], [0,-1*z_end[0]], linewidth=4)
axs[0,0].plot([0,optimal_dive_x_end], [0,-1*optimal_dive_z_end], linewidth=4)
axs[0,0].set_xlabel("Horizontal Position [m]")
axs[0,0].set_ylabel("Depth [m]")
axs[0,0].legend(["Current", "Optimal"])
axs[0,0].set_title("Glide 1")

axs[0,1].plot([0,x_end[1]], [0,-1*z_end[1]], linewidth=4)
axs[0,1].plot([0,optimal_climb_x_end], [0,-1*optimal_climb_z_end], linewidth=4)
axs[0,1].set_xlabel("Horizontal Position [m]")
axs[0,1].set_ylabel("Depth [m]")
axs[0,1].legend(["Current", "Optimal"])
axs[0,1].set_title("Glide 2")

axs[1,0].plot([0,x_end[2]], [0,-1*z_end[2]], linewidth=4)
axs[1,0].plot([0,optimal_dive_x_end], [0,-1*optimal_dive_z_end], linewidth=4)
axs[1,0].set_xlabel("Horizontal Position [m]")
axs[1,0].set_ylabel("Depth [m]")
axs[1,0].legend(["Current", "Optimal"])
axs[1,0].set_title("Glide 3")

axs[1,1].plot([0,x_end[3]], [0,-1*z_end[3]], linewidth=4)
axs[1,1].plot([0,optimal_climb_x_end], [0,-1*optimal_climb_z_end], linewidth=4)
axs[1,1].set_xlabel("Horizontal Position [m]")
axs[1,1].set_ylabel("Depth [m]")
axs[1,1].legend(["Current", "Optimal"])
axs[1,1].set_title("Glide 4")
plt.savefig("images/optimal_dives_comparison.png", dpi=300, bbox_inches="tight")
plt.show()

# calculate the absolute and percent improvements for each glide
errors = []
percent_errors = []

for i, x_pt in enumerate(x_end):
    if i%2 == 0:
        err = np.abs(x_pt - optimal_dive_x_end)
        per_err = err/x_pt
        errors.append(err)
        percent_errors.append(per_err)
    else:
        err = np.abs(x_pt - optimal_climb_x_end)
        per_err = err/x_pt
        errors.append(err)
        percent_errors.append(per_err)

    print(f"Glide {i+1} Abs Error: {err}")
    print(f"Glide {i+1} Percent Error: {per_err}")

# create a plot of all glides chained together
# create an array of theoretical x and z positions
x_pos = np.concatenate(([0], np.cumsum(x_end)))
z_pos = -np.concatenate(([0], np.cumsum(z_end)))

# create an array of optimized x and z positions
optimal_x_pos = np.array([0,optimal_dive_x_end, optimal_dive_x_end+optimal_climb_x_end, 2*optimal_dive_x_end+optimal_climb_x_end, 2*(optimal_dive_x_end+optimal_climb_x_end)])
optimal_z_pos = -1*np.array([0,optimal_dive_z_end, optimal_dive_z_end+optimal_climb_z_end, 2*optimal_dive_z_end+optimal_climb_z_end, 2*(optimal_dive_z_end+optimal_climb_z_end)])

# calculate the absolute and percent total improvement
total_err = np.abs(x_pos[-1] - optimal_x_pos[-1])
total_per_err = total_err/x_pos[-1]
print(f"Total Abs Error: {total_err}")
print(f"Total Percent Error: {total_per_err}")

# create chained plot
for i in range(len(x_end)):
    plt.plot(x_pos[i:i+2], z_pos[i:i+2],
            c="#1f77b4", linewidth=3)
    plt.plot(optimal_x_pos[i:i+2], optimal_z_pos[i:i+2],
                c="#ff7f0e", linewidth=3)
    
plt.xlabel("Horizontal Position [m]")
plt.ylabel("Depth [m]")
plt.title("Optimal Glide Paths")
plt.legend(["Current", "Optimal"])
plt.savefig("images/optimal_dives_chained.png", dpi=300, bbox_inches="tight")
plt.show()

