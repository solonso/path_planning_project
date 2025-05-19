# import numpy as np

# class StateValidityChecker:
#     def __init__(self, distance=0.2, is_unknown_valid=True):
#         self.map = None
#         self.resolution = None
#         self.origin = None
#         self.there_is_map = False
#         self.distance = distance
#         self.is_unknown_valid = is_unknown_valid

#     def set(self, data, resolution, origin):
#         self.map = data
#         self.resolution = resolution
#         self.origin = np.array(origin)
#         self.there_is_map = True

#     def is_valid(self, pose):
#         coord_robo_pos = self.__position_to_map__(pose)
#         max_x, max_y = self.map.shape
#         radius_cells = max(4, int(self.distance / self.resolution))

#         for i in range(-radius_cells + 2 , radius_cells + 2):
#             for j in range(-radius_cells + 2, radius_cells + 2):
#                 if i**2 + j**2 > radius_cells**2:
#                     continue
#                 x = coord_robo_pos[0] + i
#                 y = coord_robo_pos[1] + j

#                 if x < 0 or x >= max_x or y < 0 or y >= max_y:
#                     if not self.is_unknown_valid:
#                         return False
#                     continue

#                 cell_value = self.map[x, y]
#                 if cell_value == 100 or (cell_value == -1 and not self.is_unknown_valid):
#                     return False

#         return True

#     def check_path(self, path, step_size=0.05):
#         if len(path) < 2:
#             return True

#         path = np.array(path)
#         for i in range(len(path) - 1):
#             start = path[i]
#             end = path[i + 1]
#             vec = end - start
#             dist = np.linalg.norm(vec)

#             if dist == 0:
#                 if not self.is_valid(start.tolist()):
#                     return False
#                 continue

#             num_steps = max(1, int(dist / step_size))

#             for j in range(num_steps + 1):
#                 interpolation = j / num_steps
#                 point = (1 - interpolation) * start + interpolation * end
#                 if not self.is_valid(point.tolist()):
#                     return False

#         return True

#     def __position_to_map__(self, pose):
#         x = int(round((pose[0] - self.origin[0]) / self.resolution))
#         y = int(round((pose[1] - self.origin[1]) / self.resolution))
#         return (x, y)

import numpy as np
import matplotlib.pyplot as plt

class StateValidityChecker:
    def __init__(self, distance=0.2, is_unknown_valid=True):
        self.map = None
        self.resolution = None
        self.origin = None
        self.there_is_map = False
        self.distance = distance
        self.is_unknown_valid = is_unknown_valid

    def set(self, data, resolution, origin):
        self.map = data
        self.resolution = resolution
        self.origin = np.array(origin)
        self.there_is_map = True

    def is_valid(self, pose):
        coord_robo_pos = self.__position_to_map__(pose)
        max_x, max_y = self.map.shape
        radius_cells = max(4, int(self.distance / self.resolution))

        checked_cells = []
        is_valid = True

        for i in range(-radius_cells + 2 , radius_cells + 2):
            for j in range(-radius_cells + 2, radius_cells + 2):
                if i**2 + j**2 > radius_cells**2:
                    continue
                x = coord_robo_pos[0] + i
                y = coord_robo_pos[1] + j
                checked_cells.append((x, y))

                if x < 0 or x >= max_x or y < 0 or y >= max_y:
                    if not self.is_unknown_valid:
                        is_valid = False
                        break
                    continue

                cell_value = self.map[x, y]
                if cell_value == 100 or (cell_value == -1 and not self.is_unknown_valid):
                    is_valid = False
                    break

        # if not is_valid:
        #     self.__plot_invalid_check__(pose, checked_cells)

        return is_valid

    def check_path(self, path, step_size=0.05):
        if len(path) < 2:
            return True

        path = np.array(path)
        for i in range(len(path) - 1):
            start = path[i]
            end = path[i + 1]
            vec = end - start
            dist = np.linalg.norm(vec)

            if dist == 0:
                if not self.is_valid(start.tolist()):
                    checked_cells = self.__checked_cells__(start.tolist())
                    self.__plot_invalid_check__(start.tolist(), path, checked_cells)
                    return False
                continue

            num_steps = max(1, int(dist / step_size))

            for j in range(num_steps + 1):
                interpolation = j / num_steps
                point = (1 - interpolation) * start + interpolation * end
                if not self.is_valid(point.tolist()):
                    checked_cells = self.__checked_cells__(point.tolist())
                    self.__plot_invalid_check__(point.tolist(), path, checked_cells)
                    return False

        return True
    
    def __checked_cells__(self, pose):
        coord_robo_pos = self.__position_to_map__(pose)
        max_x, max_y = self.map.shape
        radius_cells = max(4, int(self.distance / self.resolution))
        checked = []

        for i in range(-radius_cells + 2, radius_cells + 2):
            for j in range(-radius_cells + 2, radius_cells + 2):
                if i**2 + j**2 > radius_cells**2:
                    continue
                x = coord_robo_pos[0] + i
                y = coord_robo_pos[1] + j
                if 0 <= x < max_x and 0 <= y < max_y:
                    checked.append((x, y))
        return checked
    
    def __plot_invalid_check__(self, pose, path, checked_cells):
        if self.map is None:
            print("No map to display.")
            return

        plt.figure(figsize=(6, 6))
        plt.imshow(self.map.T, origin='lower', cmap='gray', interpolation='nearest')
        plt.colorbar(label='Occupancy Value')

        # Plot the full path
        map_path = [self.__position_to_map__(p) for p in path]
        path_x, path_y = zip(*map_path)
        plt.plot(path_x, path_y, 'g-', label='Path')

        # Robot pose
        map_x, map_y = self.__position_to_map__(pose)
        plt.plot(map_x, map_y, 'ro', label='Invalid Position')

        # Checked cells
        for x, y in checked_cells:
            plt.plot(x, y, 'bs', markersize=4)

        plt.title('Invalid Path Check')
        plt.legend()
        plt.xlabel("Map X")
        plt.ylabel("Map Y")
        plt.grid(True)
        plt.tight_layout()
        plt.show(block=True)
        

    def __position_to_map__(self, pose):
        x = int(round((pose[0] - self.origin[0]) / self.resolution))
        y = int(round((pose[1] - self.origin[1]) / self.resolution))
        return (x, y)

    def __plot_invalid_check__(self, pose, checked_cells):
        if self.map is None:
            print("No map to display.")
            return

        plt.figure(figsize=(6, 6))
        plt.imshow(self.map.T, origin='lower', cmap='gray', interpolation='nearest')
        plt.colorbar(label='Occupancy Value')

        # Robot pose
        map_x, map_y = self.__position_to_map__(pose)
        plt.plot(map_x, map_y, 'ro', label='Robot Position')

        # Checked cells
        for x, y in checked_cells:
            plt.plot(x, y, 'bs', markersize=4)

        plt.title('Invalid Position Check')
        plt.legend()
        plt.xlabel("X")
        plt.ylabel("Y")
        plt.grid(True)
        plt.tight_layout()

        # Block execution until window is closed
        plt.show(block=True)
