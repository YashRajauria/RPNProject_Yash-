import numpy as np
import pybullet as p
import pybullet_data as pd
import open3d as o3d 
import time 
import os 

from map.pcd_map import PCDMap
from planning.jps_planner import jps_3d
from trajectory.min_snap import minimum_snap_3d
from planning.corridor import generate_corridor_3d as generate_corridor
from simulation.quadrotor_env import QuadrotorEnv
from trajectory.sampler import trajectory_sample

#VISUALIZATION UTILITY 
def draw_pcd_in_pybullet(points, skip=10):
    for i in range(0, len(points), skip):
        p.addUserDebugLine(points[i], points[i] + [0, 0, 0.01], [0, 0, 0], 1)

def visualize_raw_path(path):
    for i in range(len(path)-1):
        p.addUserDebugLine(path[i], path[i+1], [1, 0, 0], 3)
        p.addUserDebugLine(path[i], np.array(path[i]) + [0,0, 0.2], [1, 0, 0], 2)

def draw_ellipsoid_corridors(ellipsoids):
    import pybullet as p 
    for center, Q in ellipsoids:
        eigvals, _ = np.linalg.eigh(Q)
        a, b, c = 1.0 / np.sqrt(eigvals)

        num_segments = 16 
        t = np.linspace(0, 2*np.pi, num_segments)
        color = [0, 0.8, 0]

        for j in range(num_segments - 1):
            # XY Plane Ring
            p.addUserDebugLine(
                [center[0] + a*np.cos(t[j]), center[1] + b*np.sin(t[j]), center[2]],
                [center[0] + a*np.cos(t[j+1]), center[1] + b*np.sin(t[j+1]), center[2]],
                color, 3, lifeTime=0)
            # YZ Plane Ring
            p.addUserDebugLine(
                [center[0], center[1] + b*np.cos(t[j]), center[2] + c*np.sin(t[j])],
                [center[0], center[1] + b*np.cos(t[j+1]), center[2] + c*np.sin(t[j+1])],
                color, 3, lifeTime=0)
            # XZ Plane Ring
            p.addUserDebugLine(
                [center[0] + a*np.cos(t[j]), center[1], center[2] + c*np.sin(t[j])],
                [center[0] + a*np.cos(t[j+1]), center[1], center[2] + c*np.sin(t[j+1])],
                color, 3, lifeTime=0)


# PATH REDUCTION
def reduce_path_3d(path, angle_thresh=np.deg2rad(10)):
    if len(path) <= 2: return path 
    reduced = [path[0]]
    for i in range(1, len(path)-1):
        p_prev, p_curr, p_next = map(np.array, [path[i-1], path[i], path[i+1]])
        v1, v2 = p_curr - p_prev, p_next - p_curr
        v1 /= (np.linalg.norm(v1) + 1e-6)
        v2 /= (np.linalg.norm(v2) + 1e-6)
        if np.arccos(np.clip(np.dot(v1, v2), -1.0, 1.0)) > angle_thresh:
            reduced.append(path[i])
    reduced.append(path[-1])
    return reduced


# TIME ALLOCATION
def compute_cumulative_times(path, v_max=3.0, a_max=2.0):
    times = [0.0]
    for i in range(len(path)-1):
        dist = np.linalg.norm(np.array(path[i+1]) - np.array(path[i]))
        dist_accel = (v_max**2) / a_max

        if dist >= dist_accel:
            dt = (dist / v_max) + (v_max / a_max)
        else:
            dt = 2 * np.sqrt(dist / a_max)

        # prevent zero-time segments
        dt = max(dt, 1.0)
        times.append(times[-1] + dt)

    return times


# VISUALIZATION (Ellipsoidal corridors)
def visualize_ellipsoids(ellipsoids):
    for center, Q in ellipsoids:
        eigvals, eigvecs = np.linalg.eigh(Q)
        radii = 1.0 / np.sqrt(eigvals)
        for i in range(3):  # Draw 3 orthogonal lines for each ellipsoid for lightweight viz 
            start = center - radii[i] * eigvecs[:, 1]
            end = center + radii[i] * eigvecs[:,1]
            p.addUserDebugLine(start, end, [0, 1, 0], 1)

def visualize_trajectory_3d(px, py, pz, times):
    pts = []
    t_vals = np.linspace(0, times[-1], 600)
    for t in t_vals:
        x,y,z = trajectory_sample(px, py, pz, times, t)
        pts.append([float(x), float(y), float(z)])
    for i in range(len(pts)-1):
        p.addUserDebugLine(pts[i], pts[i+1], [0, 0, 1], 2)


        
# MAP SETUP
npy_path = "map/mech_lab_points.npy"
print("[INFO] Loading math data from .npy...")
lab_map = PCDMap(npy_path, inflation_radius=0.25)
print("[INFO] Showing map visualization. Close the window to continue...")
pcd_viz = o3d.geometry.PointCloud()
pcd_viz.points = o3d.utility.Vector3dVector(lab_map.points)
pcd_viz.paint_uniform_color([0, 0, 0])
o3d.visualization.draw_geometries([pcd_viz])

start = (1.0, 1.0, 1.5) #Start 1m above ground
goal = (10.0, 5.0, 1.5)


# PATH PLANNING
print("[INFO] Starting Jump Point Search...")
path = jps_3d(lab_map, start, goal, resolution=0.5)

if path:
    print(f"[SUCCESS] Path found with {len(path)} jump points!")
else:
    print("[ERROR] JPS could not find a path.")
# CORRIDORS & TRAJECTORY 
corridors = generate_corridor(lab_map, path, inflation=0.5)
times = compute_cumulative_times(path, v_max=3.0)

px, py, pz = None, None, None
try:
    print("[INFO] Attempting Minimum Snap Optimization...")
    px, py, pz = minimum_snap_3d(path, times, corridors)
except Exception as e:
    print(f"[WARNING] Optimization failed: {e}")
    print("[INFO] Bypassing to visualization mode...")

#SIMULATION 
env = QuadrotorEnv(gui=True)

draw_pcd_in_pybullet(lab_map.points, skip=100)
visualize_raw_path(path)

if px is not None:
    visualize_ellipsoids(corridors)
    visualize_trajectory_3d(px, py, pz, times)
else:
    print("[INFO] Optimization failed or was bypassed. Showing only raw path.")

#Safety Check (small delay to let Pybullet to stabilize)
import time 
time.sleep(1.0)

if env.drone is None or env.drone < 0:
    print("[ERROR] Drone failed to load. Check your URDF path.")
    exit()

#3D Control loop
if px is not None:
    t, dt = 0, 0.01
    while t < times[-1] + 3.0:
        try:
            pos, vel = env.get_state()

            p.resetDebugVisualizerCamera(
                cameraDistance=0.5,    # Very close for the "driver" feel
                cameraYaw=45,          # Angle looking forward
                cameraPitch=-20,       # Slight tilt down to see the path/obstacles
                cameraTargetPosition=pos
            )  
        except p.error:
            print("[WARNING] Physics server busy, skipping frame...")
            env.step(dt)
            continue 

        if t <= times[-1]:
            x_d, y_d, z_d = trajectory_sample(px, py, pz, times, t)
            target = np.array([x_d, y_d, z_d])
        else:
            target = np.array(path[-1]) # Final waypoint position to prevent drifting 
        
        acc = 12.0 * (target - pos) + 6.0 * (-vel) #Simple PD control 
        env.apply_control(acc)


        env.step(dt)
        t += dt 
        time.sleep(dt) 
else:
    print("[INFO] Optimization bypassed. PyBullet open for inspection. Press Ctrl+C to exit.")
    try:
        while p.getConnectionInfo():
            env.step(0.01)
            time.sleep(0.01)
    except p.error:
        print("[INFO] GUI window closed by user.")

print("[INFO] SImulation complete.")
env.close()