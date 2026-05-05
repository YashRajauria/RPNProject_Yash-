import heapq
import numpy as np 

def jps_3d(pcd_map, start, goal, resolution=0.5):
    # Convert points to grid-aligned tuples for dictionary hashing 
    def to_grid(pos):
        return tuple(np.round(np.array(pos) / resolution) * resolution)
    
    start_g = to_grid(start)
    goal_g = to_grid(goal)

    open_set = []
    heapq.heappush(open_set, (0, start_g))

    came_from = {}
    g_score = {start_g: 0}
    
    #26-neighbor expansion for 3D jumping 
    directions = [(dx, dy, dz) for dx in [-resolution, 0 , resolution]
                  for dy in [-resolution, 0, resolution]
                  for dz in [-resolution, 0, resolution] if not (dx == 0 and dy == 0 and dz == 0)]

    while open_set:
        _, current = heapq.heappop(open_set)

        if current == goal_g:
            return reconstruct_path(came_from, current)
        
        for d in directions:
            #Jump as far as possible in direction 'd'
            jump_point = jump(pcd_map, current, d, goal_g, resolution)

            if jump_point and jump_point not in g_score:
                dist = np.linalg.norm(np.array(jump_point) - np.array(current))
                new_g = g_score[current] + dist 

                h = np.linalg.norm(np.array(goal_g) - np.array(jump_point))
                g_score[jump_point] = new_g
                heapq.heappush(open_set, (new_g + h, jump_point))
                came_from[jump_point] = current 
    
    return None 

def jump(pcd_map, current, direction, goal, res):
    next_pt = current

    while True:
        next_pt = (next_pt[0] + direction[0],
                   next_pt[1] + direction[1],
                   next_pt[2] + direction[2])
        
        #Collision Check 
        if not pcd_map.is_free(*next_pt):
            return None 
        #Goal Check 
        if np.allclose(next_pt, goal, atol= res/2):
            return next_pt
        
        return next_pt
def reconstruct_path(came_from, current):
    path = [current]
    while current in came_from:
        current = came_from[current]
        path.append(current)
    return path[::-1]
