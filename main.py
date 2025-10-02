from OptimizeEnergy import TwoPointMissionOptimizer
import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

v_wind = (5000000, 0) 
points = [
    (0, 0, 0),  # Start point
    (1000, 0, 200)  # End point
]

def main(): 
    d1 = TwoPointMissionOptimizer(
        rho=1.225,  # kg/m^3
        S=0.5,  # m^2
        CD0=0.03,
        k=0.05,
        mass=5.0,  # kg
        battery_capacity_Wh=200,  # Wh
        motor_power_limit_W=500,  # W
        v_wind=v_wind,  # m/s wind vector (vx, vy)
        start_point=points[0],
        end_point=points[-1],
        max_time=600  # seconds
    )

    result, time, total_E_Wh, path_points = d1.optimize_mission()
    print(result.x[:len(points) - 1])  # print speeds

    print("Points (x, y, z):")
    for p in points:
        print(p)
    print("Path Points (x, y, z):")
    for p in path_points:
        print(p)
    print("Total Time (s):", time)
    print("Total Energy (Wh):", total_E_Wh)

    plot_flight_path(points[0], path_points, points[-1])


def plot_flight_path(start_point, waypoints, end_point):
    # Plotting the 3D flight path
    all_points = np.array([start_point] + waypoints + [end_point])
    xs = [p[0] for p in all_points]
    ys = [p[1] for p in all_points]
    zs = [p[2] for p in all_points]

    fig = plt.figure(figsize=(8, 6))
    ax = fig.add_subplot(111, projection='3d')

    ax.plot(xs, ys, zs, marker='o', color='blue', label='Flight Path')

    ax.quiver(
        start_point[0], start_point[1], start_point[2],
        v_wind[0], v_wind[1], 0,
        length=100, color='red', normalize=True, label='Wind Direction'
    )
    # Highlight start and end
    ax.scatter(*start_point, color='green', s=100, label='Start')
    ax.scatter(*end_point, color='red', s=100, label='End')

    # Labels
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.set_zlabel("Z (m) Altitude")
    ax.set_title("3D Drone Flight Path")
    ax.legend()

    plt.show()

main()
    