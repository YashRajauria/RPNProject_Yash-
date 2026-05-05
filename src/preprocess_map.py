import open3d as o3d 
import numpy as np 
import os 

def preprocess():
    base_dir = os.path.dirname(os.path.abspath(__file__))
    input_pcd = os.path.join(base_dir, "mech_lab.pcd")
    output_npy = os.path.join(base_dir, "map", "mech_lab_points.npy")
    output_obj = os.path.join(base_dir, "map", "mech_lab_mesh.obj")

    os.makedirs(os.path.dirname(output_npy), exist_ok= True)

    if not os.path.exists(input_pcd):
        print(f"[ERROR] Could not find {input_pcd}")
        return 
    
    #Downsample slightly to keep the KDTree fast 
    print(f"[1/3] Loading PCD file: {input_pcd}...")
    pcd = o3d.io.read_point_cloud(input_pcd)

    # Check if the cloud actually contains points
    if pcd.is_empty():
        print(f"[ERROR] PCD file at {input_pcd} is empty or invalid.")
        return

    # Now it is safe to downsample
    print("[INFO] Downsampling point cloud...")
    pcd = pcd.voxel_down_sample(voxel_size=0.3)

    #Save NUMPY for math 
    print(f"[2/3] Saving NumPy binary for collision math...")
    points = np.asarray(pcd.points)
    np.save(output_npy, points)

    #Generate Mesh for GUI 
    print(f"[3/3] Generating Mesh for Pybullet (Poisson Reconstruction)...")
    search_param = o3d.geometry.KDTreeSearchParamHybrid(radius=0.1, max_nn=30)
    pcd.estimate_normals(search_param=search_param)

    mesh, _ = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(pcd, depth=8)

    mesh.remove_degenerate_triangles()
    mesh.remove_duplicated_triangles()
    
    o3d.io.write_triangle_mesh(output_obj, mesh)

    print("-" * 30)
    print("SUCCESS: Optimized files created!")
    print("-" * 30)

if __name__ == "__main__":
    preprocess()