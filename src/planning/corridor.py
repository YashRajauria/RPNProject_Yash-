import numpy as np 
import pybullet as pb 

def generate_corridor_3d(map_obj, path, inflation=0.6, safety_margin=0.2):

    corridors = []

    #Get bounds from the PCD to prevent infinite expansion 
    min_bound, max_bound = map_obj.get_bounds()

    # SAFETY CHECK
    def is_safe_3d(x, y, z):
        return map_obj.is_free(x, y, z)
    
    #Segment-based 3D corridors 
    for i in range(len(path) - 1):
        p1 = np.array(path[i])
        p2 = np.array(path[i+1])

        xmin, ymin, zmin = np.minimum(p1, p2)
        xmax, ymax, zmax = np.maximum(p1,p2)

        #3D Expansion (Iterative greedy expansion)
        step = 0.2
        expanding = True 

        while expanding:
            expanding = False 

            # Expand X
            if xmin - step >= min_bound[0] and is_safe_3d(xmin - step, (ymin+ymax)/2, (zmin+zmax)/2):
                xmin -= step 
                expanding = True 
            if xmax + step <= max_bound[0] and is_safe_3d(xmax+step, (ymin+ymax)/2, (zmin+zmax)/2):
                xmax += step 
                expanding = True 
        

            # Expand Y 
            if ymin - step >= min_bound[1] and is_safe_3d((xmin+xmax)/2, ymin - step, (zmin+zmax)/2):
                ymin -= step
                expanding = True 
            if ymax + step <= max_bound[1] and is_safe_3d((xmin+xmax)/2, ymax + step, (zmin+zmax)/2):
                ymax += step 
                expanding = True
        
            # Expand Z 
            if zmin - step >= min_bound[2] and is_safe_3d((xmin+xmax)/2, (ymin+ymax)/2, zmin - step):
                zmin -= step 
                expanding = True 
            if zmax + step <= max_bound[2] and is_safe_3d((xmin+xmax)/2, (ymin+ymax)/2, zmax + step):
                zmax += step 
                expanding = True 
        
        corridors.append((xmin,xmax, ymin, ymax, zmin, zmax))

    #Convert to 3D Ellipsoids 
    ellipsoids = []
    for i, (xmin, xmax, ymin, ymax, zmin, zmax) in enumerate(corridors):
        #center 
        center = np.array([(xmin + xmax)/2, (ymin + ymax)/2, (zmin+zmax)/2])
        #radii
        a = (xmax - xmin) / 2 + inflation
        b = (ymax - ymin) / 2 + inflation
        c = (zmax - zmin) / 2 + inflation

        # 3x3 Ellipsoid Matrix Q
        Q = np.diag([1.0/(a**2), 1.0/(b**2), 1.0/(c**2)])

        #Ensure the path point is strictly inside (Numerical Slack)
        p = np.array(path[i])
        val = (p - center).T @ Q @ (p - center)
        if val > 1.0:
            scale = np.sqrt(val)*1.1
            Q = Q / (scale**2)
            a, b, c = a * scale, b * scale, c * scale 

        ellipsoids.append({'center': center, 'Q': Q, 'radii': (a, b, c)})

    return ellipsoids
