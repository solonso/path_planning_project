import rospy
import numpy as np
import tf
from nav_msgs.msg import Odometry, OccupancyGrid
from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion
from std_msgs.msg import Bool

class NextBestView:
    def __init__(self, map_msg, odom_pose, nb_samples, occupancy_radius, max_sample_radius, weights, unknown_if_free=False):
        self.map = map_msg
        self.map.data = np.array(map_msg.data).reshape(map_msg.info.height, map_msg.info.width).T
        self.unknown_if_free = unknown_if_free

        self.current_position = np.array(odom_pose)
        self.current_position_grid = self._pos_to_grid((odom_pose[0], odom_pose[1]))

        self.occupancy_world = occupancy_radius
        self.nb_samples = nb_samples
        self.max_sample_radius = max_sample_radius
        self.w_d, self.w_f, self.w_ct = weights
        if not np.isclose(sum(weights), 1.0):
            raise ValueError("Weights must sum to 1")

        self.previous_scans = set()
        self.l_sq = int((2.0 / self.map.info.resolution) ** 2)
        self.overlap_threshold = 0.4 * self.l_sq

    def _is_valid_candidate(self, x: int, y: int):
        if (x < 0 or x >= self.map.info.width or y < 0 or y >= self.map.info.height):
            return False

        occupancy_grid = int(self.occupancy_world / self.map.info.resolution)
        for x_new in range(x - occupancy_grid, x + occupancy_grid + 1):
            for y_new in range(y - occupancy_grid, y + occupancy_grid + 1):
                if (x_new < 0 or x_new >= self.map.info.width or y_new < 0 or y_new >= self.map.info.height):
                    return False
                if self.map.data[x_new, y_new] == 100:
                    return False
                if self.map.data[x_new, y_new] == -1 and not self.unknown_if_free:
                    return False
        return True

    def _pos_to_grid(self, pos):
        x = int((pos[0] - self.map.info.origin.position.x) / self.map.info.resolution)
        y = int((pos[1] - self.map.info.origin.position.y) / self.map.info.resolution)
        return (x, y)

    def _grid_to_pos(self, grid):
        x = grid[0] * self.map.info.resolution + self.map.info.origin.position.x
        y = grid[1] * self.map.info.resolution + self.map.info.origin.position.y
        return (x, y)

    def _create_pose(self, x, y, theta):
        pose = Pose()
        pose.position = Point(x, y, 0)
        quaternion = tf.transformations.quaternion_from_euler(0, 0, theta)
        pose.orientation = Quaternion(*quaternion)
        return pose

    def _create_grid_circle(self, x, y, radius):
        area = []
        for i in range(-radius, radius + 1):
            for j in range(-radius, radius + 1):
                if i**2 + j**2 <= radius**2:
                    area.append((int(x + i), int(y + j)))
        return area

    def _is_frontier(self, gx, gy):
        if gx < 0 or gx >= self.map.info.width or gy < 0 or gy >= self.map.info.height:
            return False
        if self.map.data[gx, gy] != 0:
            return False
        for nx in (gx-1, gx, gx+1):
            for ny in (gy-1, gy, gy+1):
                if 0 <= nx < self.map.info.width and 0 <= ny < self.map.info.height:
                    if self.map.data[nx, ny] == -1:
                        return True
        return False

    def _is_contour(self, gx, gy):
        if gx < 0 or gx >= self.map.info.width or gy < 0 or gy >= self.map.info.height:
            return False
        if self.map.data[gx, gy] != 100:
            return False
        for nx in (gx-1, gx, gx+1):
            for ny in (gy-1, gy, gy+1):
                if 0 <= nx < self.map.info.width and 0 <= ny < self.map.info.height:
                    if self.map.data[nx, ny] in (0, -1):
                        return True
        return False

    def _create_grid_rectangle(self, x, y, width, height):
        area = []
        for i in range(-width // 2, width // 2 + 1):
            for j in range(-height // 2, height // 2 + 1):
                area.append((x + i, y + j))
        return area

    def generate_free_space_candidates(self):
        candidates = []
        res = self.map.info.resolution
        cx, cy = self.current_position_grid
        r_max_g = int(self.max_sample_radius / res)
        while len(candidates) < self.nb_samples:
            rho = r_max_g * np.sqrt(np.random.rand())
            phi = 2.0 * np.pi * np.random.rand()
            gx = cx + int(rho * np.cos(phi))
            gy = cy + int(rho * np.sin(phi))
            yaw = np.random.uniform(-np.pi, np.pi)
            if self._is_valid_candidate(gx, gy):
                candidates.append((gx, gy, yaw))
        return candidates

    def compute_view_metrics(self, candidate):
        gx, gy, _ = candidate
        r_g = int(2.0 / self.map.info.resolution)
        cells = self._create_grid_circle(gx, gy, r_g)
        f_cnt = sum(self._is_frontier(x, y) for x, y in cells)
        c_cnt = sum(self._is_contour(x, y) for x, y in cells)
        dist = np.hypot(gx - self.current_position_grid[0], gy - self.current_position_grid[1])
        inv_d = 1.0 / (1.0 + dist)
        return inv_d, f_cnt, c_cnt

    def compute_overlap_score(self, candidate):
        gx, gy, _ = candidate
        r_g = int(2.0 / self.map.info.resolution)
        fov_area = self._create_grid_circle(gx, gy, r_g)
        overlap_voxels = sum((cell in self.previous_scans) for cell in fov_area)
        if overlap_voxels > self.overlap_threshold:
            return 0.01
        else:
            return 1.0

def compute_NBV(map_msg: OccupancyGrid,
                odom_pose: tuple,
                nb_samples=100,
                occupancy_radius=0.2,
                max_sample_radius=5.0,
                weights=(0.2, 0.6, 0.2)):

    nbv = NextBestView(map_msg, odom_pose, nb_samples, occupancy_radius, max_sample_radius, weights)
    candidates = nbv.generate_free_space_candidates()
    if not candidates:
        print("No valid candidates found.")
        return None

    metrics = [nbv.compute_view_metrics(c) for c in candidates]
    d_arr, f_arr, c_arr = map(np.array, zip(*metrics))

    d_arr = d_arr.astype(float)
    f_arr = f_arr.astype(float)
    c_arr = c_arr.astype(float)

    if d_arr.max(): d_arr /= d_arr.max()
    if f_arr.max(): f_arr /= f_arr.max()
    if c_arr.max(): c_arr /= c_arr.max()

    o_arr = np.array([nbv.compute_overlap_score(c) for c in candidates])
    u = (nbv.w_d * d_arr + nbv.w_f * f_arr + nbv.w_ct * c_arr) * o_arr

    best_candidate = candidates[np.argmax(u)]
    x_grid, y_grid, theta = best_candidate
    nbv.previous_scans.add((x_grid, y_grid))
    x_world, y_world = nbv._grid_to_pos((x_grid, y_grid))

    print(f"Best NBV → x: {x_world:.2f}, y: {y_world:.2f}, theta: {theta:.2f} rad")
    return nbv._create_pose(x_world, y_world, theta)


# import rospy
# import numpy as np
# import tf
# from nav_msgs.msg import Odometry, OccupancyGrid
# from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion
# from std_msgs.msg import Bool

# class NextBestView:
#     def __init__(self, map_msg, odom_pose, nb_samples, occupancy_radius, max_sample_radius, weights, unknown_if_free=False):
#         """
#         Parameters:
#             map_msg: latest OccupancyGrid message
#             odom_pose: (x, y, yaw) tuple from robot pose
#             nb_samples: number of random samples to generate
#             occupancy_radius: radius around the robot to check for obstacles
#             max_sample_radius: maximum radius for sampling candidates
#             weights: weights for distance, field of view, and coverage
#         """
#         self.map = map_msg
#         self.map.data = np.array(map_msg.data).reshape(map_msg.info.height, map_msg.info.width).T
#         self.unknown_if_free = unknown_if_free

#         self.current_position = np.array(odom_pose)
#         self.current_position_grid = self._pos_to_grid((odom_pose[0], odom_pose[1]))

#         self.occupancy_world = occupancy_radius
#         self.nb_samples = nb_samples
#         self.max_sample_radius = max_sample_radius
#         self.w_d, self.w_f, self.w_ct = weights
#         if not np.isclose(sum(weights), 1.0):
#             raise ValueError("Weights must sum to 1")
            

#     # ========================= UTILS =========================
#     def _is_valid_candidate(self, x : int, y : int):
#         """
#         Check if the candidate position is valid.
#         This function checks if the candidate position is within the map bounds
#         and not too close to obstacles.
#         Parameters:
#             candidate (tuple): The candidate position in grid (x, y).
#         """
#         # Check if the candidate is within the map bounds
#         if (x < 0 or x >= self.map.info.width or
#             y < 0 or y >= self.map.info.height):
#             return False
        
#         # Convert robot occupancy into grid coordinates
#         occupancy_grid = int(self.occupancy_world / self.map.info.resolution)

#         # Check if the candidate position is too close to obstacles
#         for x_new in range(x - occupancy_grid, x + occupancy_grid + 1):
#             for y_new in range(y - occupancy_grid, y + occupancy_grid + 1):
#                 # Check if the new position is within the map bounds
#                 if (x_new < 0 or x_new >= self.map.info.width or
#                     y_new < 0 or y_new >= self.map.info.height):
#                     return False
                
#                 # Check if the new position is occupied
#                 if self.map.data[x_new, y_new] == 100:
#                     return False
#                 if self.map.data[x_new, y_new] == -1 and not self.unknown_if_free:
#                     return False
#         return True
    
#     def _pos_to_grid(self, pos):
#         """
#         Convert a position (x, y) to grid coordinates.
#         This function converts the position to grid coordinates based on the map resolution and origin.
#         Parameters:
#             pos (tuple): The position in world coordinates (x, y).
#         """
#         x = int((pos[0] - self.map.info.origin.position.x) / self.map.info.resolution)
#         y = int((pos[1] - self.map.info.origin.position.y) / self.map.info.resolution)
#         return (x, y)

#     def _grid_to_pos(self, grid):    
#         """
#         Convert grid coordinates to a position (x, y).
#         This function converts the grid coordinates to world coordinates based on the map resolution and origin.
#         Parameters:
#             grid (tuple): The grid coordinates (x, y).
#         """
#         x = grid[0] * self.map.info.resolution + self.map.info.origin.position.x
#         y = grid[1] * self.map.info.resolution + self.map.info.origin.position.y
#         return (x, y)
 
#     def _create_pose(self, x, y, theta):
#         """
#         Create a Pose object from the given position and orientation.
#         This function creates a Pose object from the given position (x, y) and orientation (theta).
#         Parameters:
#             x (float): The x coordinate of the position.
#             y (float): The y coordinate of the position.
#             theta (float): The orientation in radians.
#         """
#         pose = Pose()
#         pose.position = Point(x, y, 0)
#         quaternion = tf.transformations.quaternion_from_euler(0, 0, theta)
#         pose.orientation = Quaternion(*quaternion)
#         return pose
    
#     def _create_grid_circle(self, x, y, radius):
#         """
#         Create a circular area around the given position.
#         This function creates a circular area around the given position (x, y) with the specified radius.
#         Parameters:
#             x (float): The x coordinate of the center of the circle.
#             y (float): The y coordinate of the center of the circle.
#             radius (float): The radius of the circle.
#         """
#         area = []
#         for i in range(-radius, radius + 1):
#             for j in range(-radius, radius + 1):
#                 if i**2 + j**2 <= radius**2:

#                     area.append((int(x + i), int(y + j)))
#         return area
    
#     #####
#     def _is_frontier(self, gx, gy):
#         # first keep indices inside the map
#         if gx < 0 or gx >= self.map.info.width or gy < 0 or gy >= self.map.info.height:
#             return False

#         if self.map.data[gx, gy] != 0:          # not free
#             return False

#         for nx in (gx-1, gx, gx+1):
#             for ny in (gy-1, gy, gy+1):
#                 if 0 <= nx < self.map.info.width and 0 <= ny < self.map.info.height:
#                     if self.map.data[nx, ny] == -1:   # neighbour unknown
#                         return True
#         return False


#     def _is_contour(self, gx, gy):
#         # keep indices inside the map
#         if gx < 0 or gx >= self.map.info.width or gy < 0 or gy >= self.map.info.height:
#             return False

#         if self.map.data[gx, gy] != 100:            # not occupied
#             return False

#         for nx in (gx-1, gx, gx+1):
#             for ny in (gy-1, gy, gy+1):
#                 if 0 <= nx < self.map.info.width and 0 <= ny < self.map.info.height:
#                     if self.map.data[nx, ny] in (0, -1):      # touches free or unknown
#                         return True
#         return False


#     #####
    
#     def _create_grid_rectangle(self, x, y, width, height):
#         """
#         Create a rectangular area around the given position.
#         This function creates a rectangular area around the given position (x, y) with the specified width and height.
#         Parameters:
#             x (float): The x coordinate of the center of the rectangle.
#             y (float): The y coordinate of the center of the rectangle.
#             width (float): The width of the rectangle.
#             height (float): The height of the rectangle.
#         """
#         area = []
#         for i in range(-width // 2, width // 2 + 1):
#             for j in range(-height // 2, height // 2 + 1):
#                 area.append((x + i, y + j))
#         return area
  
#     # ========================= LOGIC =========================
#     def generate_free_space_candidates(self):
#         # """
#         # Generate candidate positions by iterating over known free space in the map.
#         # Only selects cells with value 0 (free), and within max_sample_radius.
#         # """
#         # candidates = []
#         # max_radius = int(self.max_sample_radius / self.map.info.resolution)

#         # for x in range(self.map.info.width):
#         #     for y in range(self.map.info.height):
#         #         if self.map.data[x, y] == 0:  # Free space
#         #             dx = x - self.current_position_grid[0]
#         #             dy = y - self.current_position_grid[1]
#         #             dist = np.sqrt(dx**2 + dy**2)
#         #             if dist <= max_radius:
#         #                 theta = np.arctan2(dy, dx)
#         #                 if self._is_valid_candidate(x, y):
#         #                     candidates.append((x, y, theta))
#         #                     if len(candidates) > self.nb_samples:
#         #                         break
#         # return candidates
#         """
#         Draw nb_samples random camera poses around the robot.
#         Sampling is uniform in area (use sqrt on the radius) and
#         yaw is uniform in [-π, π].
#         """
#         candidates = []
#         res     = self.map.info.resolution
#         cx, cy  = self.current_position_grid
#         r_max_g = int(self.max_sample_radius / res)

#         while len(candidates) < self.nb_samples:
#             # polar draw – uniform in the disc
#             rho  = r_max_g * np.sqrt(np.random.rand())
#             phi  = 2.0 * np.pi * np.random.rand()
#             gx   = cx + int(rho * np.cos(phi))
#             gy   = cy + int(rho * np.sin(phi))
#             yaw  = np.random.uniform(-np.pi, np.pi)

#             if self._is_valid_candidate(gx, gy):
#                 candidates.append((gx, gy, yaw))

#         return candidates

    
#     # def compute_view_score(self, candidate):
#     #     """
#     #     Compute the score for a candidate position.
#     #     This function computes the score for a candidate position based on
#     #     distance, field of view, and coverage.
#     #     Parameters:
#     #         candidate (tuple): The candidate position (x, y, theta).
#     #     """
#     #     x, y , _ = candidate
#     #     scanned_area = []
#     #     radius = int(2.0 / self.map.info.resolution)

#     #     # create a circular area around the candidate position
#     #     scanned_area = self._create_grid_circle(x, y, radius)

#     #     # Count known/unknown cells in the scanned area
#     #     known_area = [(x, y) for x, y in scanned_area if 0 <= x < self.map.info.width and 0 <= y < self.map.info.height]
#     #     known_cells = sum(self.map.data[x, y] != -1 for x, y in known_area)
#     #     unknown_cells = len(known_area) - known_cells
        
#     #     total_cells = known_cells + unknown_cells

#     #     # Compute distance score
#     #     #x_grid, y_grid = self._pos_to_grid((x, y))
#     #     distance = np.sqrt((x - self.current_position_grid[0])**2 + (y - self.current_position_grid[1])**2)
       

#     #     # Compute scores
#     #     distance_score = 1.0 / (1.0 + distance)             # Inverse distance
#     #     coverage_score = unknown_cells / total_cells if total_cells else 0.0  # Fraction of unknown cells
#     #     fov_score = 1.0 / (1.0 + len(scanned_area))         # Inverse number of cells in the scanned area

#     #     # Compute final score
#     #     score = (self.w_d * distance_score) + (self.w_f * fov_score) + (self.w_ct * coverage_score)

#     #     return score

#     def compute_view_metrics(self, candidate):
#         gx, gy, _ = candidate
#         r_g   = int(2.0 / self.map.info.resolution)
#         cells = self._create_grid_circle(gx, gy, r_g)

#         f_cnt = sum(self._is_frontier(x, y) for x, y in cells)
#         c_cnt = sum(self._is_contour(x, y)  for x, y in cells)

#         dist  = np.hypot(gx - self.current_position_grid[0],
#                         gy - self.current_position_grid[1])
#         inv_d = 1.0 / (1.0 + dist)

#         return inv_d, f_cnt, c_cnt

    
# # def compute_NBV(map_msg: OccupancyGrid, 
# #                 odom_pose: tuple, 
# #                 nb_samples=100, 
# #                 occupancy_radius=0.2,
# #                 max_sample_radius=5.0, 
# #                 # weights=(0.1, 0.8, 0.1)):
# #                 weights = (0.2, 0.6, 0.2)):   # distance, frontier, contour

# def compute_NBV(map_msg: OccupancyGrid,
#                 odom_pose: tuple,
#                 nb_samples=100,
#                 occupancy_radius=0.2,
#                 max_sample_radius=5.0,
#                 weights=(0.2, 0.6, 0.2)):   # distance, frontier, contour

#     """
#     Compute the next best view for the robot.
#     This function computes the next best view for the robot based on the
#     current map and robot pose. It generates random candidates and selects
#     the best candidate based on the computed score.
#     Parameters:
#         map_msg (OccupancyGrid): The latest occupancy grid map.
#         odom_pose (tuple): The current robot pose (x, y, yaw).
#         nb_samples (int): Number of random samples to generate.
#         occupancy_radius (float): Radius around the robot to check for obstacles.
#         max_sample_radius (float): Maximum radius for sampling candidates.
#         weights (tuple): w_d, w_f, w_ct weights for distance, field of view, and coverage.
#     """
#     nbv = NextBestView(map_msg, odom_pose, nb_samples, occupancy_radius, max_sample_radius, weights)
#     candidates = nbv.generate_free_space_candidates()
#     if not candidates:
#         print("No valid candidates found.")
#         return None
    
#     ###
#     metrics = [nbv.compute_view_metrics(c) for c in candidates]
    
#     # d_arr, f_arr, c_arr = map(np.array, zip(*metrics))

#     # if d_arr.max(): d_arr /= d_arr.max()
#     # if f_arr.max(): f_arr /= f_arr.max()
#     # if c_arr.max(): c_arr /= c_arr.max()

#     d_arr, f_arr, c_arr = map(np.array, zip(*metrics))

#     d_arr = d_arr.astype(float)
#     f_arr = f_arr.astype(float)
#     c_arr = c_arr.astype(float)

#     if d_arr.max(): d_arr /= d_arr.max()
#     if f_arr.max(): f_arr /= f_arr.max()
#     if c_arr.max(): c_arr /= c_arr.max()

#     u = nbv.w_d * d_arr + nbv.w_f * f_arr + nbv.w_ct * c_arr
#     best_candidate   = candidates[np.argmax(u)]
#     ####

#     # scores = [nbv.compute_view_score(c) for c in candidates]
#     # best_candidate = candidates[np.argmax(scores)]
#     x_grid, y_grid, theta = best_candidate
#     x_world, y_world = nbv._grid_to_pos((x_grid, y_grid))

#     print(f"Best NBV → x: {x_world:.2f}, y: {y_world:.2f}, theta: {theta:.2f} rad")
#     return nbv._create_pose(x_world, y_world, theta)


# if __name__ == '__main__':
#     rospy.init_node('next_best_view', anonymous=True)
#     rospy.loginfo("Next Best View Node Initialized")

#     # Subscribe to the map and odometry topics
#     bridge_pub = rospy.Publisher("/bridge_activation", Bool, queue_size=1, latch=True)
#     bridge_pub.publish(True)

#     # Example usage
#     map_msg = rospy.wait_for_message('/projected_map', OccupancyGrid)
#     bridge_pub.publish(False)
#     odom_msg = rospy.wait_for_message('/turtlebot/odom_ground_truth', Odometry)
#     odom_pose = (odom_msg.pose.pose.position.x, odom_msg.pose.pose.position.y, 0.0)  # Assuming yaw is 0 for simplicity

#     compute_NBV(map_msg, odom_pose, nb_samples=100, occupancy_radius=0.2, max_sample_radius=5.0, weights=(0.2, 0.6, 0.2))