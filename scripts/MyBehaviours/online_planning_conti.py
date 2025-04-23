import numpy as np
from tqdm import tqdm
import copy 
import math
import rospy
from pick_up_objects_task.srv import CheckPath

from MyBehaviours.dubins import Dubins



def wrap_angle(angle):
    return (angle + ( 2.0 * np.pi * np.floor( ( np.pi - angle ) / ( 2.0 * np.pi ) ) ) )

class StateValidityChecker:
    """ Checks if a position or a path is valid given an occupancy map."""

    # Constructor
    def __init__(self, distance=0.1, is_unknown_valid=True):
        # map: 2D array of integers which categorizes world occupancy
        self.map = None 
        # map sampling resolution (size of a cell))                            
        self.resolution = None
        # world position of cell (0, 0) in self.map                      
        self.origin = None
        # set method has been called                          
        self.there_is_map = False
        # radius arround the robot used to check occupancy of a given position                 
        self.distance = distance                    
        # if True, unknown space is considered valid
        self.is_unknown_valid = is_unknown_valid    

        # Set occupancy map, its resolution and origin. 
    def set(self, data, resolution, origin):
        self.map = data
        self.resolution = resolution
        self.origin = np.array(origin)
        self.there_is_map = True
    
    # Given a pose, returs true if the pose is not in collision and false othewise.
    def is_valid(self, pose):
        coord_robo_pos = self.__position_to_map__(pose)
        
        # Get dimensions from map array
        max_x, max_y = self.map.shape
        
        cells_to_check = 1#int(self.distance / self.resolution)
        
        for i in range(-cells_to_check, cells_to_check + 1):
            for j in range(-cells_to_check, cells_to_check + 1):
                x = coord_robo_pos[0] + i
                y = coord_robo_pos[1] + j
                
                # Check boundaries using actual map shape
                if x < 0 or x >= max_x or y < 0 or y >= max_y:
                    return self.is_unknown_valid  # Handle out-of-bounds as unknown
                
                cell_value = self.map[x, y]
                
                if cell_value == 100:    # Occupied cell
                    return False
                if cell_value == -1:     # Unknown cell
                    return self.is_unknown_valid
                    
        return True

    # Given a path, returs true if the path is not in collision and false othewise.
    def check_path(self, path, step_size=0.05):
        waypoints = []  # Store interpolated points

        # Discretizing the path
        for i in range(len(path) - 1):
            start = np.array(path[i])  
            end = np.array(path[i + 1])  
            vec = end - start          
            dist = np.linalg.norm(vec)

            if dist == 0:  # Ensuring identical waypoints are checked
                if not self.is_valid(start.tolist()):
                    return False
                continue

            num_steps = int(dist / step_size)  # Number of interpolation steps

            for j in range(num_steps):
                interpolation = float(j) / num_steps
                x = start[0] * (1 - interpolation) + end[0] * interpolation
                y = start[1] * (1 - interpolation) + end[1] * interpolation
                x_cell, y_cell = self.__position_to_map__((x, y))
                for xc in range(x_cell - 3, x_cell + 3):
                    for yc in range(y_cell - 5, y_cell + 5):
                        if xc < 0 or xc >= self.map.shape[0] or yc < 0 or yc >= self.map.shape[1]:
                            continue
                        if self.map[xc, yc] == 100:
                            return False

                waypoints.append((x, y))

        # Checking all waypoints for validity
        for w in waypoints:
            if not self.is_valid(w):
                return False

        # Ensuring the first and last waypoints are checked
        if len(path) > 0 and not self.is_valid(path[0]):
            return False
        if len(path) > 0 and not self.is_valid(path[-1]):
            return False

        return True

    # Transform position with respect the map origin to cell coordinates
    def __position_to_map__(self, pose):

        # TODO: convert world position to map coordinates. 
        x = int(round((pose[0] - self.origin[0]) / self.resolution))
        y = int(round((pose[1] - self.origin[1]) / self.resolution))
        return (x, y)
    
# Define Planner class (you can take code from Autonopmous Systems course!)
class Conti_Planner:
    def  __init__(self, start, goal,state_validity_checker, max_iterations=10000, dominion=[-10, 10, -10, 10], dq=0.5, p=0.2):
        # define constructor ...
        self.svc = state_validity_checker
        self.max_iter = max_iterations
        self.dominion = dominion
        self.dq = dq
        self.p = p

        # initialize dubins planner with fixed radius and resolution
        self.dubins = Dubins(radius=0.4, point_separation=0.05)  # adjust if needed
        print("Dubins planner initialized with radius =", self.dubins.radius)



        self.goal = goal
        self.start = start

        # self.nodes = [{'point': np.array(self.start)[:2], 'parent': None, 'cost' : 0}]
        ########
        # self.start must already contain yaw; if not, append 0.0 here.
        # if len(self.start) == 2:
        #     # self.start = self.start + [0.0]
        #     self.start = self.start + (0.0,)  # Fix: tuple addition

        if len(self.start) == 2:
            self.start = list(self.start) + [0.0]
        else:
            self.start = list(self.start)


        self.nodes = [{'point': np.array(self.start),    # [x, y, ψ]
                    'parent': None,
                    'cost': 0}]
        ########
        # self.expand_obstacle()
    
    def expand_obstacle(self):
        # turtlebot_size = 0.18
        inflation_pixels = 1#int(round( turtlebot_size/ self.svc.resolution))
        # Expand the obstacles in the map
        grid = copy.deepcopy(self.svc.map) # make copy not ot everwrite 
        # For each pixel in the map
        for i in range(self.svc.map.shape[0]): 
            for j in range(self.svc.map.shape[1]):
                # if pixel is obstacle
                if self.svc.map[i,j]==100:
                    # for each neighbor of the pixel
                    for k in range(-inflation_pixels,inflation_pixels):
                        for l in range(-inflation_pixels,inflation_pixels):
                            # check neighbor is in the map
                            if i+k>=0 and i+k<self.svc.map.shape[0] and j+l>=0 and j+l<self.svc.map.shape[1]:
                                # make naighbor an 
                                grid[i+k,j+l]=100
        print("Obstacle expanded")
        #re assign the expanded grid to the map
        self.svc.map = grid

    # def compute_path(self, q_goal):
    #     q_goal = np.array(q_goal)
    #     for _ in tqdm(range(self.max_iter)):
    #         # Get valid random point
    #         q_rand = self.find_valid_random_point()
            
    #         # Finding nearest node
    #         # q_near = self.nearest_vertex(q_rand)

    #         q_near = self.nearest_vertex(q_rand)
    #         if q_near is None:
    #             continue  # No valid parent found for this sample
            
    #         # Steer towards random point
    #         # q_new = self.steer(q_near['point'], q_rand)
    #         ########
    #         q_new, segment = self.steer(q_near['point'], q_rand)
    #         if q_new is None or segment is None:
    #             continue

    #         if not self.check_segment(segment):
    #             continue
    #         #######

            
    #         # Check path validity
    #         # if self.check_segment(q_new, q_near['point']):
    #         #######
    #         if self.check_segment(segment):
    #         #######
    #             # Find nearby nodes
    #             near_nodes = self.find_near_nodes(q_new, max_dist=5)
                
    #             # Initialize cost through nearest node
    #             # min_cost = q_near['cost'] + np.linalg.norm(q_new - q_near['point'])
    #             #####
    #             min_cost = q_near['cost'] + np.sum(np.linalg.norm(np.diff(segment, axis=0), axis=1))
    #             #######
    #             q_new_parent = q_near
                
    #             # Check for cheaper paths through nearby nodes
    #             for node in near_nodes:
    #                 # if self.check_segment(q_new, node['point']):
    #                 if self.check_segment(segment):
    #                     # potential_cost = node['cost'] + np.linalg.norm(q_new - node['point'])
    #                     potential_cost = node['cost'] + np.linalg.norm(q_new[:2] - node['point'][:2])

    #                     if potential_cost < min_cost:
    #                         min_cost = potential_cost
    #                         q_new_parent = node
                
    #             # Add new node to tree with optimal parent
    #             new_node = self.add_new_node(q_new, q_new_parent, min_cost, segment=segment)
                
    #             # TODO:Rewire tree 
    #             # self.rewire(new_node, near_nodes)
                
    #             # Check goal proximity
    #             # if (np.linalg.norm(new_node['point'] - q_goal) <= self.dq and 
    #             #     self.check_segment(new_node['point'], q_goal)):
    #             if (np.linalg.norm(new_node['point'][:2] - q_goal[:2]) <= self.dq and 
    #                 self.check_segment([new_node['point'][:2], q_goal[:2]])):
    #                 print("Checking goal proximity. node:", new_node['point'], "goal:", q_goal)

                    
    #                 # Add goal node to tree
    #                 # goal_cost = new_node['cost'] + np.linalg.norm(q_goal - new_node['point'])
    #                 goal_cost = new_node['cost'] + np.linalg.norm(q_goal[:2] - new_node['point'][:2])
    #                 # goal_node = self.add_new_node(q_goal, new_node, goal_cost)
    #                 goal_segment = [new_node['point'], q_goal]
    #                 goal_node = self.add_new_node(q_goal, new_node, goal_cost, segment=goal_segment)
                    
    #                 # Reconstruct and validate full path
    #                 total_path = self.reconstruct_path(goal_node)
    #                 total_path = [p[:2] for p in total_path]

                    
    #                 # return total_path
    #                 if self.svc.check_path(total_path):
    #                     # Smooth path
    #                     smth_path = self.smooth_path(total_path, self.start, q_goal)
    #                     smth_path = [p[:2] for p in smth_path]
    #                     if self.svc.check_path(smth_path):
    #                         return smth_path
        
    #     raise ValueError("Path not found\n")

    def compute_path(self, q_goal):
        if len(q_goal) == 2:
            q_goal = np.array(list(q_goal) + [0.0])
        else:
            q_goal = np.array(q_goal)

        q_goal = np.array(q_goal)
        for _ in tqdm(range(self.max_iter)):
            q_rand = self.find_valid_random_point()
            q_near = self.nearest_vertex(q_rand)
            if q_near is None:
                continue

            q_new, segment = self.steer(q_near['point'], q_rand)
            if q_new is None or segment is None:
                continue
            if not self.check_segment(segment):
                continue

            near_nodes = self.find_near_nodes(q_new, max_dist=5)
            min_cost = q_near['cost'] + np.sum(np.linalg.norm(np.diff(segment, axis=0), axis=1))
            q_new_parent = q_near

            for node in near_nodes:
                if self.check_segment(segment):
                    potential_cost = node['cost'] + np.linalg.norm(q_new[:2] - node['point'][:2])
                    if potential_cost < min_cost:
                        min_cost = potential_cost
                        q_new_parent = node

            new_node = self.add_new_node(q_new, q_new_parent, min_cost, segment=segment)

            if (np.linalg.norm(new_node['point'][:2] - q_goal[:2]) <= self.dq and 
                self.check_segment([new_node['point'][:2], q_goal[:2]])):

                print("Checking goal proximity. node:", new_node['point'], "goal:", q_goal)

                goal_cost = new_node['cost'] + np.linalg.norm(q_goal[:2] - new_node['point'][:2])
                goal_segment = [new_node['point'], q_goal]
                goal_node = self.add_new_node(q_goal, new_node, goal_cost, segment=goal_segment)

                total_path = self.reconstruct_path(goal_node)

                # Do not truncate here
                if self.svc.check_path([p[:2] for p in total_path]):
                    smth_path = self.smooth_path(total_path, self.start, q_goal)
                    if self.svc.check_path([p[:2] for p in smth_path]):
                        return smth_path

        raise ValueError("Path not found\n")


    #Done 5
    def smooth_path(self, path, start, goal):
        path = [p[:2] for p in path]
        start = start[:2]
        goal = goal[:2]

        # Optionally, you can implement a finction to smooth the RRT path.
        if len(path) < 2:
            return path
        
        smooth = [goal]  # Starting with goal
        current = goal
        counter = 0
        max_iterations = 10000  # Safety limit

        while True:
            found_connection = False
            # Check points backward from start to goal (exclude goal)
            for point in reversed(path[:-1]):  
                # if self.svc.check_path([point, current]):
                if self.svc.check_path([point[:2], current[:2]]):

                    smooth.append(point)
                    current = point
                    found_connection = True
                    break  # Move to next segment
            
            # Add this check to use found_connection properly
            if not found_connection:
                print("No connection found in iteration")
                break  # Exit if no progress made

            # Check if we've reached near the start
            if self.is_close(current, start):
                break

            # Avoid infinite loops
            counter += 1
            if counter >= max_iterations:
                # print("Max iterations reached")
                return path  # Fallback to original path

        smooth.reverse()  # Reverse to start-to-goal order
        return smooth

    #Done 1
    def sample_random_point(self):
        if np.random.random() < self.p:
            return (self.goal[0], self.goal[1])
        else:
            while True:
                # Sample a continuous point within the dominion bounds
                x = np.random.uniform(self.dominion[0], self.dominion[1])  # min_x to max_x
                y = np.random.uniform(self.dominion[2], self.dominion[3])  # min_y to max_y

                # Convert the continuous position to map grid indices
                map_idx = self.svc.__position_to_map__([x, y])
                
                # Check if the indices are within the bounds of the map array
                if (0 <= map_idx[0] < self.svc.map.shape[0]) and (0 <= map_idx[1] < self.svc.map.shape[1]):
                    # Check if the cell is free (assuming free cells are marked with 0)
                    if self.svc.map[map_idx] == 0:
                        # return (x, y)
                        #####
                        return (x, y, np.random.uniform(-np.pi, np.pi))
                    

                    
    #Done 2
    # def nearest_vertex(self, q_rand):
    #     min_dist = np.inf
    #     nearest = None
    #     tree = self.nodes
    #     for node in tree:
    #         if node['point'] is None:
    #             continue  # Skip invalid nodes
    #         # Extract 2D coordinates
    #         node_x = node['point'][0]
    #         node_y = node['point'][1]
            
    #         # Equivalent distance calculation
    #         # dist = np.hypot(node_x - q_rand[0], node_y - q_rand[1])
    #         ######
    #         dist = np.linalg.norm(np.array([node_x, node_y]) - np.array(q_rand[:2]))


    #         if dist < min_dist:
    #             min_dist = dist
    #             nearest = node  # Return the full node object
    #     return nearest
    #
    # def nearest_vertex(self, q_rand):
    #     best = None
    #     best_cost = float('inf')
    #     for node in self.nodes:
    #         try:
    #             dub_opts = self.dubins.all_options(node['point'], q_rand)
    #             best_opt = min(dub_opts, key=lambda x: x[0])  # shortest path
    #             if best_opt[0] < best_cost:
    #                 best = node
    #                 best_cost = best_opt[0]
    #         except:
    #             continue
    #     return best

    def nearest_vertex(self, q_rand):
        best = None
        best_cost = float('inf')
        for node in self.nodes:
            try:
                dub_opts = self.dubins.all_options(node['point'], q_rand)
                finite_opts = [opt for opt in dub_opts if opt[0] != float('inf')]
                if not finite_opts:
                    continue  # ← safe here, inside the for-loop
                best_opt = min(finite_opts, key=lambda x: x[0])
                if best_opt[0] < best_cost:
                    best = node
                    best_cost = best_opt[0]
            except Exception as e:
                # log error if needed
                continue
        return best

   

    #Done 3
    # def steer(self, q_near, q_rand):
    #     q_near_np = np.array(q_near)
    #     q_rand_np = np.array(q_rand)
    #     direction = q_rand_np - q_near_np
    #     dist = np.linalg.norm(direction)

    #     if dist == 0:
    #         return q_near_np
        
    #     if self.dq > dist:
    #         return q_rand_np  # Return full random_point if within delta_q range
        
    #     step = min(self.dq, dist)
    #     direction_unit = direction / dist

    #     q_new = q_near_np + direction_unit * step
    #     return np.array([(q_new[0]), (q_new[1])])

    def steer(self, q_near, q_rand):
        dub_opts = self.dubins.all_options(q_near, q_rand)
        # best_opt = min(dub_opts, key=lambda x: x[0])
        finite_opts = [opt for opt in dub_opts if opt[0] != float('inf')]
        if not finite_opts:
            return None, None  # ← no continue here, just return
        best_opt = min(finite_opts, key=lambda x: x[0])


        path_pts = self.dubins.generate_points(q_near, q_rand, best_opt[1], best_opt[2])

        if len(path_pts) < 2:
            return None, None  # can't steer

        # get cumulative arc length
        dists = np.linalg.norm(np.diff(path_pts, axis=0), axis=1)
        cum_dists = np.hstack(([0], np.cumsum(dists)))
        idx = np.searchsorted(cum_dists, self.dq)

        if idx >= len(path_pts):
            idx = len(path_pts) - 1

        q_new_xy = path_pts[idx]
        if idx+1 < len(path_pts):
            delta = path_pts[idx+1] - path_pts[idx]
        else:
            delta = path_pts[idx] - path_pts[idx-1]
        psi = np.arctan2(delta[1], delta[0])
        q_new = np.array([q_new_xy[0], q_new_xy[1], psi])
        # segment = path_pts[:idx+1]
        segment = []
        # for pt in path_pts[:idx+1]:
        #     segment.append([pt[0], pt[1], psi])  # Add fixed heading
        for pt in path_pts[:idx+1]:
            if len(pt) == 3:
                segment.append(pt)
            else:
                segment.append([pt[0], pt[1], psi])  # fallback


        return q_new, segment

    
    #Done 4
    # def reconstruct_path(self, goal_node):
    #     path = [goal_node['point']]
    #     current = goal_node
    #     # Loop until start node (parent is None)
    #     while current['parent'] is not None:

    #         # 
    #         parent_found = None
    #         for node in self.nodes:  #
    #             if np.array_equal(node['point'], current['parent']):
    #                 parent_found = node
    #                 break
                    
    #         if parent_found is None:  # 
    #             break
                
    #         current = parent_found
    #         path.append(current['point'])  # 
        
    #     return path[::-1]  # 

    # def reconstruct_path(self, goal_node):
    #     full_path = []
    #     current = goal_node
    #     while current['parent'] is not None:
    #         full_path = current['segment'] + full_path  # prepend
    #         current = next(node for node in self.nodes if np.array_equal(node['point'], current['parent']))
    #     return full_path

    def reconstruct_path(self, goal_node):
        full_path = []
        current = goal_node
        while current['parent'] is not None:
            full_path = current['segment'] + full_path  # prepend Dubins arc
            current = next(node for node in self.nodes if np.array_equal(node['point'], current['parent']))
        return full_path


    
    ####Check###
    # def add_new_node(self, new_point, parent_node, new_node_cost):
    #     parent_point = parent_node['point'] if parent_node and 'point' in parent_node else None
    #     cost = new_node_cost if parent_point is not None else 0  # Ensure proper cost assignment
        
    #     new_node = {
    #         'point': new_point,
    #         'parent': parent_point,
    #         'cost': cost
    #     }
    #     self.nodes.append(new_node)
    #     return new_node

    def add_new_node(self, new_point, parent_node, new_node_cost, segment=None):
        parent_point = parent_node['point'] if parent_node and 'point' in parent_node else None
        cost = new_node_cost if parent_point is not None else 0

        new_node = {
            'point': new_point,
            'parent': parent_point,
            'cost': cost,
            'segment': segment  # NEW: save segment
        }
        self.nodes.append(new_node)

        if segment is not None:
            assert all(len(p) == 3 for p in segment), f"Invalid segment: {segment}"

        return new_node
        ####
    
    def find_valid_random_point(self):
        qrand = self.sample_random_point()
        return qrand if self.svc.is_valid(qrand) else self.find_valid_random_point()

    # def check_segment(self, q_new, q_near):
    #     return self.svc.check_path([q_new, q_near])

    ####
    # def check_segment(self, segment):
    #     return self.svc.check_path(segment.tolist(), step_size=0.02)
    def check_segment(self, segment):
        # segment can be either list or np.ndarray — handle both
        if hasattr(segment, "tolist"):
            return self.svc.check_path(segment.tolist(), step_size=0.02)
        return self.svc.check_path(segment, step_size=0.02)
    ####


    def find_near_nodes(self, new_point, max_dist):
        near = []
        new_point_arr = np.array(new_point[:2])
        for node in self.nodes:
            node_point_arr = np.array(node['point'][:2])
            if np.linalg.norm(new_point_arr - node_point_arr) <= max_dist:

                near.append(node)

        # new_point_arr = np.array(new_point)  # Convert new_point to a NumPy array
        # for node in self.nodes:
        #     node_point = np.array(node['point'][:2])
        #     if np.linalg.norm(np.subtract(new_point_arr, node_point)) <= max_dist:
        #         near.append(node)
        return near


    def rewire(self, new_node, near_nodes):
        for node in near_nodes:
            new_cost = new_node['cost'] + np.linalg.norm(new_node['point'][:2] - node['point'][:2])
            if new_cost < node['cost'] and self.check_segment(new_node['point'][:2], node['point'][:2]):
                node['parent'] = new_node['point']
                node['cost'] = new_cost
                self.update_descendant_costs(node)

    def update_descendant_costs(self, node):
        for child in [n for n in self.nodes if np.array_equal(n['parent'], node['point'])]:
            child['cost'] = node['cost'] + np.linalg.norm(child['point'] - node['point'])
            self.update_descendant_costs(child)

    def is_close(self, a, b, tol=0.01):
        if a is None or b is None:
            return False
        # print(f"Checking proximity: {np.linalg.norm(np.array(a)-np.array(b)) <= tol}")
        # return np.linalg.norm(np.array(a)-np.array(b)) <= tol
        return np.linalg.norm(np.array(a[:2]) - np.array(b[:2])) <= tol



# Planner: This function has to plan a path from start_p to goal_p. To check if a position is valid the 
# StateValidityChecker class has to be used. The planning dominion must be specified as well as the maximum planning time.
# The planner returns a path that is a list of poses ([x, y]).
# def compute_path(start_p, goal_p, state_validity_checker, dominion, max_iterations=1000):
#     # Validate start and goal positions
#     if not state_validity_checker.is_valid(start_p) :#or not state_validity_checker.is_valid(goal_p):
#         return []
    
#     # CORRECTED PARAMETER ORDER
#     planner = Conti_Planner(
#         start=start_p,
#         goal=goal_p,  # Was missing this parameter
#         state_validity_checker=state_validity_checker,
#         max_iterations=max_iterations,
#         dominion=dominion,
#         dq=2, # try increasing this for dubins to use (1 before)
#         p=0.2
#     )

#     # Compute raw path using RRT*
#     raw_path = planner.compute_path(goal_p)  # Pass goal to planner's method
#     ####
#     raw_path = [p[:2] for p in raw_path]
    
    
#     # Smooth the path if one was found
#     if not raw_path:
#         return []
    
#     # smooth_path = planner.smooth_path(raw_path, start_p, goal_p)
    
#     # Final validation check
#     # if state_validity_checker.check_path(smooth_path):
#     #     return smooth_path
#     # return []
#     # if state_validity_checker.check_path(raw_path):
#     #     return raw_path

#     if state_validity_checker.check_path(raw_path):
#         return raw_path


#     return []
def compute_path(start_p, goal_p, state_validity_checker, dominion, max_iterations=1000):
    if not state_validity_checker.is_valid(start_p):
        return []

    planner = Conti_Planner(
        start=start_p,
        goal=goal_p,
        state_validity_checker=state_validity_checker,
        max_iterations=max_iterations,
        dominion=dominion,
        dq=2,
        p=0.2
    )

    raw_path = planner.compute_path(goal_p)

    # Use 2D version for checking only
    if state_validity_checker.check_path([p[:2] for p in raw_path]):
        return raw_path

    return []



# Controller: Given the current position and the goal position, this function computes the desired 
# lineal velocity and angular velocity to be applied in order to reah the goal.
# def move_to_point(current, goal, Kv=0.5, Kw=0.5):
    
#     # TODO: Use a proportional controller which sets a velocity command to move from current position to goal (u = Ke)
#     # To avoid strange curves, first correct the orientation and then the distance. 
#     # Hint: use wrap_angle function to maintain yaw in [-pi, pi]
#     # This function should return only  linear velocity (v) and angular velocity (w)
#     psi_d = np.arctan2(goal[1] - current[1], goal[0] - current[0])  
#     w_d = Kw * wrap_angle(psi_d - current[2])
#     v_d = 0
#     if abs(w_d) < 0.05: 
#         v_d = Kv * np.linalg.norm(goal - current[0:2])
#     return v_d, w_d