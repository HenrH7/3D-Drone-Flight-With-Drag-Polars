# -*- coding: utf-8 -*-
"""
Drone Mission Optimization

Created on Monday Sep 22 2025

process:
    get flight path
        optimal path to get from point A to point B
"""

import math
import numpy as np
import bezier
from scipy.optimize import minimize


class TwoPointMissionOptimizer:

    def __init__(self, rho, S, CD0, k, mass, battery_capacity_Wh, motor_power_limit_W, v_wind, start_point, end_point, max_time=20):
        # Constants
        self.g = 9.81  # m/s^2
        self.rho = rho
        self.S = S
        self.CD0 = CD0
        self.k = k

        # Drone specs
        self.mass = mass
        self.battery_capacity_Wh = battery_capacity_Wh
        self.motor_power_limit_W = motor_power_limit_W

        # Mission profile
        self.start_point = start_point
        self.end_point = end_point
        self.v_wind = v_wind  # (vx, vy) wind vector
        self.max_time = max_time  # max mission time in seconds


    def total_drag_coefficient(self, CL):
        return self.CD0 + (CL**2 * self.k)

    def lift_coefficient(self, v_air):
        """Lift coefficient based on airspeed"""
        return (self.mass * self.g) / (0.5 * (v_air)**2 * self.rho * self.S)

    def power_required(self, v_x, v_y, v_z):
        """Power needed due to aerodynamic drag (3D airspeed vector)"""

        # Airspeed vector 
        v_air_x = v_x - self.v_wind[0]
        v_air_y = v_y - self.v_wind[1]
        v_air_z = v_z  # assuming no vertical wind

        # Full 3D relative airspeed
        v_air = math.sqrt(v_air_x**2 + v_air_y**2 + v_air_z**2)
        v_air = max(v_air, 0.01)  # avoid divide by zero

        # Lift coefficient required for level flight
        CL = self.lift_coefficient(v_air)

        # Drag force using drag polar
        drag_force = 0.5 * self.rho * v_air**2 * self.S * self.total_drag_coefficient(CL)
    
        # Power = Drag * velocity
        return drag_force * v_air

    def bezier_curve(self, control_points, num_points=100):
        nodes = np.asfortranarray(control_points).T
        curve = bezier.Curve(nodes, degree=len(control_points) - 1)
        s_vals = np.linspace(0, 1, num_points)
        points = curve.evaluate_multi(s_vals).T
        return points
    
    def compute_path(self, x):
        E_total_J = 0.0
        time_total = 0.0

        # Speed for segment
        speed = x[0]

        # Bezier curve control points
        point1 = (x[1], x[2], x[3])
        point2 = (x[4], x[5], x[6])
        control_points = [self.start_point, point1, point2, self.end_point]
        
        # Sample the points along the Bezier curve
        path_points = self.bezier_curve(control_points, num_points=100)

        for i in range(len(path_points) - 1):
            p0 = path_points[i]
            p1 = path_points[i + 1]

            # Distance between points
            dist = math.sqrt((p1[0] - p0[0])**2 + (p1[1] - p0[1])**2 + (p1[2] - p0[2])**2)
            dt = dist / speed  # time for this segment

            # Horizontal components of velocity
            v_x = (p1[0] - p0[0]) / dt
            v_y = (p1[1] - p0[1]) / dt
            v_z = (p1[2] - p0[2]) / dt  # not used in horizontal power calc

            # Get power required
            P_required = self.power_required(v_x, v_y, v_z) + self.mass * self.g * v_z  # in Watts
            P_required = max(P_required, 0) # ensure non-negative (this is only if no regen)

            # Add to total energy
            E_segment_J = P_required * dt  # Energy for this segment in Joules
            E_total_J += E_segment_J

            # Add to total time
            time_total += dt

        return E_total_J, time_total, path_points
    
    def objective_function(self, x):
        e, t, _ = self.compute_path(x)
        return e
        
    def constraint_battery(self, x):
        E_total_J, _, _ = self.compute_path(x)
        E_total_Wh = E_total_J / 3600
        return self.battery_capacity_Wh - E_total_Wh

    def constraint_motor_power(self, x):
        return 1

    def constraint_time(self, x):
        _, time, _ = self.compute_path(x)
        return self.max_time - time

    def optimize_mission(self):
        # Initial guess 
        # [speed, point1_x, point1_y, point1_z, point2_x, point2_y, point2_z]
        x0 = [10.0]
        
        # Add control points (2 points in 3D), and interpolate initial guesses
        for point in range(2):  # 2 points
            for i in range(2):  # x, y
                coord = self.start_point[i] + (self.end_point[i] - self.start_point[i]) * (point + 1) / 3
                x0.append(coord) 
            x0.append(0)  # z initial guess


        # Bounds
        bounds = [
            (5.0, 20.0),  # speed bounds (small drone)

            # control point 1 (allow some deviation, 50m)
            (min(self.start_point[0], self.end_point[0]) - 50, max(self.start_point[0], self.end_point[0]) + 50),  # x1
            (min(self.start_point[1], self.end_point[1]) - 50, max(self.start_point[1], self.end_point[1]) + 50),  # y1
            (0, 100),  # z1

            # control point 2 (allow some deviation, 50m)
            (min(self.start_point[0], self.end_point[0]) - 50, max(self.start_point[0], self.end_point[0]) + 50),  # x2
            (min(self.start_point[1], self.end_point[1]) - 50, max(self.start_point[1], self.end_point[1]) + 50),  # y2 
            (0, 100)  # z2
        ]
        

        # Constraints
        constraints = [
            {'type': 'ineq', 'fun': self.constraint_battery},
            {'type': 'ineq', 'fun': self.constraint_motor_power},
            {'type': 'ineq', 'fun': self.constraint_time}
        ]

     

        # Run optimization
        result = minimize(self.objective_function, x0, constraints=constraints, bounds=bounds, method='Nelder-Mead')

        if result.success is False:
            print("Optimization failed:", result.message)
        else: 
            e_J, time, path_points = self.compute_path(result.x)
            total_E_Wh = e_J / 3600


            return result, time, total_E_Wh, path_points
        return None, None, None, None
