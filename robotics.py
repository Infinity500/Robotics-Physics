import numpy as np
import matplotlib.pyplot as plt

g = 9.81 
theta_deg = 60
theta = np.radians(theta_deg)

inch_to_m = 0.0254
goal_depth_in = 41.7
goal_height_in = 72.0

goal_depth = goal_depth_in * inch_to_m
rim_height = goal_height_in * inch_to_m

ball_diameter = 0.15 
ball_radius = ball_diameter / 2.0

h_front = rim_height + ball_radius  
h_back  = rim_height - ball_radius  

cos2 = np.cos(theta)**2
tan_theta = np.tan(theta)

def speed_range_for_distance(D):
    denom_front = 2 * cos2 * (D * tan_theta - h_front)
    if denom_front <= 0:
        return None, None, None 

    v_min = np.sqrt(g * D**2 / denom_front)

    x_back = D + goal_depth
    denom_back = 2 * cos2 * (x_back * tan_theta - h_back)
    if denom_back <= 0:
        return None, None, None

    v_max = np.sqrt(g * x_back**2 / denom_back)

    if v_min > v_max:
        return None, None, None

    v_recommended = 0.5 * (v_min + v_max)
    return v_min, v_max, v_recommended


D_values = np.linspace(1.0, 10.0, 200)
v_min_list = []
v_max_list = []

for D in D_values:
    vmin, vmax, _ = speed_range_for_distance(D)
    if vmin is None:
        v_min_list.append(np.nan)
        v_max_list.append(np.nan)
    else:
        v_min_list.append(vmin)
        v_max_list.append(vmax)

plt.figure(figsize=(12, 6))
plt.plot(D_values, v_min_list, label="Minimum Velocity (clear front rim)", linewidth=2)
plt.plot(D_values, v_max_list, label="Maximum Velocity (avoid back rim)", linewidth=2)

plt.fill_between(D_values, v_min_list, v_max_list, where=~np.isnan(v_min_list),
                 color='lightgreen', alpha=0.4, label="Valid Velocity Band")

plt.title("Valid Launch Velocities vs Distance (60° Launch Angle)")
plt.xlabel("Distance to Front of Goal (m)")
plt.ylabel("Velocity (m/s)")
plt.grid(True)
plt.legend()
plt.show()


D_example = 4.0
vmin, vmax, vrec = speed_range_for_distance(D_example)

if vrec is not None:
    t = np.linspace(0, 3, 500)
    x = vrec * np.cos(theta) * t
    y = vrec * np.sin(theta) * t - 0.5 * g * t**2

    mask = y >= 0
    x = x[mask]
    y = y[mask]

    plt.figure(figsize=(12, 6))
    plt.plot(x, y, label=f"Trajectory at D={D_example} m, v={vrec:.2f} m/s", linewidth=2)

    D = D_example
    plt.plot([D, D], [h_back, h_front], 'r', linewidth=4)
    plt.plot([D + goal_depth, D + goal_depth], [h_back, h_front], 'r', linewidth=4)

    plt.title("Example Projectile Trajectory Into Goal")
    plt.xlabel("Horizontal Distance (m)")
    plt.ylabel("Height (m)")
    plt.grid(True)
    plt.legend()
    plt.ylim(0, h_front + 1)
    plt.show()

else:
    print(f"No valid trajectory at D = {D_example} m")