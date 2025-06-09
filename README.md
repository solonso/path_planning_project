# path_planning_project

## Launchers

To run the simulation and behavior tree:

```
roslaunch hands_on_planning_project simulation.launch
rosrun hands_on_planning_project explore_tree_node.py

```


## Part 1 – Point Cloud and Octomap Integration
Point cloud generation from the depth camera has been implemented using nodelets.

### Used Components:
**depth_image_proc**: depth_image_proc/point_cloud_xyz, converts depth images and camera info into a point cloud.

**pcl**: pcl/PassThrough, filters the point cloud to keep only points within the optimal range of the camera.

**octomap_server**: Builds a 3D occupancy map (OctoMap) and a 2D projected occupancy grid. Configured to ignore irrelevant ground points via ground_filter parameters.
The point cloud is **forwarded to the server only** during the exploration phase, ensuring stable and meaningful map updates.

## Part 2 – Next Best View (NBV) Algorithm
A sampling-based NBV strategy has been implemented to guide autonomous exploration.
### Process
* Random candidate viewpoints are generated near the current robot position.
* Each viewpoint is scored based on its visibility of unknown and contour voxels.
* Best informative vie point is selected.

Integrated into behavior tree exploration and then selection of the best view point.
**NOTE:**: also in this case the octomap server is activated to store the map and then disable it.

## Part 3 - Compute Path & Follow Path behavior


## Package architecture

    scripts: executable programs
    src: modules needed to execute scripts
    