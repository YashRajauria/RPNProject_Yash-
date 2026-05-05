import pybullet as p 
import pybullet_data 
import numpy as np 
import time 

class QuadrotorEnv:
    def __init__(self, gui=True):
        self.gui = gui

        if gui:
            p.connect(p.GUI)
            p.configureDebugVisualizer(p.COV_ENABLE_GUI, 0)
            p.configureDebugVisualizer(p.COV_ENABLE_SHADOWS, 0)
        else:
            p.connect(p.DIRECT)
        
        p.setAdditionalSearchPath(pybullet_data.getDataPath())
        p.setGravity(0, 0, -9.81)

        self._setup_world()
        self._create_drone()

    def _setup_world(self):
        #self.plane = p.loadURDF("plane.urdf")

        #Load the lab mesh optimized 
        try:
            visual_id = p.createVisualShape(
                shapeType=p.GEOM_MESH,
                fileName="map/mech_lab_mesh.obj",
                meshScale=[1, 1, 1],
                rgbaColor=[0.9, 0.9, 0.9, 1]
            )
            self.lab_mesh = p.createMultiBody(baseMass=0, baseVisualShapeIndex=visual_id)
        except Exception as e:
            print(f"[WARNING] Could not load mesh: {e}")
        
        if self.gui:
            p.resetDebugVisualizerCamera(
                cameraDistance=12.0,
                cameraYaw=45,
                cameraPitch=-30,
                cameraTargetPosition=[5, 5, 1]
            )

    def _create_drone(self):
        base_shape = p.createVisualShape(p.GEOM_SPHERE, radius=0.1, rgbaColor=[0, 0, 1, 1])
        base_collision = p.createCollisionShape(p.GEOM_SPHERE, radius=0.1)

        self.drone = p.createMultiBody(
            baseMass = 1.0,
            baseCollisionShapeIndex=base_collision,
            baseVisualShapeIndex = base_shape,
            basePosition=[0, 0, 1.5]
        )

        arm_shape = p.createVisualShape(p.GEOM_BOX, halfExtents=[0.3, 0.02, 0.01], rgbaColor=[0.2, 0.2, 0.2, 1])

    def get_state(self):
        pos, orn = p.getBasePositionAndOrientation(self.drone)
        vel, ang_vel = p.getBaseVelocity(self.drone)
        return np.array(pos), np.array(vel)
    
    def apply_control(self, force):
        #thrust = total upward force
        force = np.array(force, dtype=float)
        force[2] += 9.81
        
        p.applyExternalForce(
            objectUniqueId=self.drone,
            linkIndex=-1,
            forceObj=force.tolist(),
            posObj=[0, 0, 0],
            flags=p.WORLD_FRAME
        )
    
    def step(self, dt=0.01):
        p.stepSimulation()
        time.sleep(dt)

    def reset(self):
        p.resetBasePositionAndOrientation(self.drone, [0, 0, 1.5], [0, 0, 0, 1])
        p.resetBaseVelocity(self.drone, [0, 0, 0], [0, 0, 0])

    def close(self):
        p.disconnect()