import open3d as o3d
import numpy as np
from scipy.spatial import KDTree


class PCDMap:
    def __init__(self, file_path, inflation_radius=0.2):
        self.inflation_radius = inflation_radius

        #Check if the file is the optimized NumPy binary 
        if file_path.endswith('.npy'):
            data = np.load(file_path, allow_pickle=True)

            if data.dtype == object:   #Ensure we are getting a proper N x 3 array 
                self.points = np.array(data.tolist())
            else:
                self.points = data
            print(f"[INFO] Loaded {len(self.points)} points from NumPy binary.")
        else:
            self.pcd = o3d.io.read_point_cloud(file_path)
            self.pcd = self.pcd.voxel_down_sample(voxel_size=0.05) 
            self.points = np.asarray(self.pcd.points)
            print(f"[INFO] Loaded {len(self.points)} points from PCD file.")
        
        #Build the tree from self.points 
        self.tree = KDTree(self.points)

    # CHECK IF CELL IS FREE
    def is_free(self, x, y, z):
        dist, _ = self.tree.query([x, y, z])
        return dist > self.inflation_radius
    
    def get_bounds(self):
        return np.min(self.points, axis = 0), np.max(self.points, axis=0)