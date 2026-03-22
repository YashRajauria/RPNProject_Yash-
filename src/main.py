import numpy as np
import pybullet as p
import time 
import imageio 
import os 

from map.grid_map import GridMap
from planning.astar import astar
from trajectory.min_snap import minimum_snap_2d
from planning.corridor import generate_corridor
from simulation.quadrotor_env import QuadrotorEnv
from trajectory.sampler import trajectory_sample


# PATH REDUCTION
def reduce_path(path, angle_thresh=np.deg2rad(10)):
    reduced = [path[0]]

    for i in range(1, len(path)-1):
        p_prev = np.array(path[i-1], dtype=float)
        p_curr = np.array(path[i], dtype= float)
        p_next = np.array(path[i+1], dtype=float)

        v1 = p_curr - p_prev
        v2 = p_next - p_curr

        v1 /= (np.linalg.norm(v1) + 1e-6)
        v2 /= (np.linalg.norm(v2) + 1e-6)

        angle = np.arccos(np.clip(np.dot(v1, v2), -1.0, 1.0))

        if angle > angle_thresh:
            reduced.append(path[i])

    reduced.append(path[-1])
    return reduced


# TIME ALLOCATION
def compute_cumulative_times(path, v_max=5.0):
    times = [0.0]

    for i in range(len(path)-1):
        dist = np.linalg.norm(np.array(path[i+1]) - np.array(path[i]))
        # prevent zero-time segments
        dt = max(dist / v_max, 1.0)
        times.append(times[-1] + dt)

    return times


# VISUALIZATION
def visualize_obstacles(grid):
    for (xmin, ymin), (xmax, ymax) in grid.obstacles:

        center = [(xmin + xmax)/2, (ymin + ymax)/2, 0.5]
        size = [(xmax - xmin)/2, (ymax - ymin)/2, 0.5]

        col = p.createCollisionShape(p.GEOM_BOX, halfExtents=size)
        vis = p.createVisualShape(
            p.GEOM_BOX,
            halfExtents=size,
            rgbaColor=[1, 0, 0, 0.8]
        )

        p.createMultiBody(0, col, vis, center)


def visualize_corridors_3d(corridors):
    for (center, Q) in corridors:
        cx, cy = center 
        
        #Eigen decomposition gives axes and rotation 
        try:
            eigvals = np.linalg.eigvals(Q)
            r = 1.0 / np.sqrt(np.min(eigvals))
        except:
            r = 1.0

        visual = p.createVisualShape(
            shapeType=p.GEOM_CYLINDER,
            radius = float(r),
            length=2.0,
            rgbaColor =[0, 1, 0, 0.15]
        )

        p.createMultiBody(
            baseMass=0,
            baseVisualShapeIndex=visual,
            basePosition=[float(cx),float(cy),1.0],

        )


def visualize_trajectory(px, py, times):
    pts = []

    t_vals = np.linspace(0, times[-1], 600)

    for t in t_vals:
        try:
            x,y = trajectory_sample(px,py,times,t)
        
            if not np.isfinite(x) or not np.isfinite(y):
                print(f"[WARN] Invalid trajectory point at t={t:.2f}")
                continue

            pts.append([float(x), float(y), 1.0])

        except:
            print(f"[ERROR] Sampling failed at t={t:.2f}: {e}")
            continue
    
    if len(pts) < 2:
        print("[ERROR] Not enough valid trajectory points!")
        return

    for i in range(len(pts)-1):
        p.addUserDebugLine(pts[i], pts[i+1], [0, 0, 1], 2)


        
# MAP SETUP
grid = GridMap(55, 55)

#Random Obstacles
num_obstacles = 40

for _ in range(num_obstacles):
    x = np.random.randint(0, 45)
    y = np.random.randint(0, 45)

    w = np.random.randint(2, 4)
    h = np.random.randint(2, 4)

    if 23 < x < 28:
        continue

    grid.add_obstacle_rect((x,y), (x+w,y+h))

#Structured narrow passage 
for y in range(0,50):
    if y not in range(20,30): 
        grid.add_obstacle_rect((25,y), (26, y+1))

for x in range(0,50):
    if x not in range(15,25):
        grid.add_obstacle_rect((x, 30), (x+1, 31))

#Clustered Obstacles 
for _ in range(5):
    cx = np.random.randint(10, 40)
    cy = np.random.randint(10, 40)

    for _ in range(3):
        dx = np.random.randint(-2,2)
        dy = np.random.randint(-2,2)

        grid.add_obstacle_rect(
            (cx+dx, cy+dy),
            (cx+dx+2, cy+dy+2)
        )

start = (3,3)
goal = (50,50)


# PATH PLANNING
path = astar(grid, start, goal)

if path is None:
    raise RuntimeError("A* failed!")

path = reduce_path(path)
print(f"[INFO] Reduced path length: {len(path)}")



# CORRIDORS
corridors = generate_corridor(grid, path, inflation=2.0)

assert len(corridors) == len(path) - 1, \
      f"Corridor mismatch: {len(corridors)} vs {len(path)-1}"




# TIME 
times = compute_cumulative_times(path)

print(f"[DEBUG] Total trajectory time: {times[-1]:.2f}s")


# MIN SNAP
try:
    px, py = minimum_snap_2d(path, times, corridors)
except Exception as e:
    print(f"[FATAL] Trajectory optimization failed: {e}")
    exit()

if not np.all(np.isfinite(px)) or not np.all(np.isfinite(py)):
    print("[FATAL] Invalid trajectory coefficients!")
    exit()

# SIMULATION
env = QuadrotorEnv(gui=True)

p.resetDebugVisualizerCamera(
    cameraDistance=25,
    cameraYaw=60,
    cameraPitch=-40,
    cameraTargetPosition=[0, 0, 0]
)

visualize_obstacles(grid)
visualize_corridors_3d(corridors)
visualize_trajectory(px, py, times)


#GIF SETUP
frames = []
desktop_path = os.path.expanduser("~/Desktop/simulation.gif")


# CONTROL LOOP
t = 0
dt = 0.01
max_steps = int((times[-1] + 3.0) / dt)
step_count = 0

while True:

    if step_count > max_steps:
        print("[INFO] Trajectory complete")
        break

    if not p.isConnected():
        print("[WARN] PyBullet disconnected")
        break

    if t <= times[-1]:
        try:
            x_des, y_des = trajectory_sample(px, py, times, t)
            pos, vel = env.get_state()

            target = np.array([x_des, y_des, 1.0])
            error = target - pos
            derror = -vel

            acc = np.array([8, 8, 15]) * error + np.array([5, 5, 8]) * derror
            force = np.array([acc[0], acc[1], 9.81 + acc[2]])

            env.apply_control(force)
            t += dt

        except Exception as e:
            print(f"[WARN] Control step failed: {e}")
            t += dt

    env.step(dt)

    # Allow rendering to stabilize
    time.sleep(0.01)

    #FRAME CAPTURE
    if step_count % 5 == 0:
        try:
            cam = p.getDebugVisualizerCamera()
            width, height = cam[0], cam[1]

            if width > 0 and height > 0:
                img = p.getCameraImage(
                    width=int(width),
                    height=int(height),
                    viewMatrix=cam[2],
                    projectionMatrix=cam[3],
                    renderer=p.ER_BULLET_HARDWARE_OPENGL,
                )

                if img is not None:
                    rgb = img[2]
                    rgb = np.reshape(rgb, (height, width, 4))[:, :, :3]
                    frames.append(rgb.astype(np.uint8))
                else:
                    print("[WARN] Camera returned None")

        except Exception as e:
            print(f"[WARN] Frame capture failed: {e}")

    step_count += 1


#SAVE GIF
print(f"[DEBUG] Frames captured: {len(frames)}")

if frames:
    print("[INFO] Saving GIF...")
    imageio.mimsave(desktop_path, frames, fps=20)
    print(f"[INFO] GIF saved at: {desktop_path}")
else:
    print("[WARN] No frames captured!")