# Path Planning Project

An autonomous exploration and path planning system for mobile robots using ROS, behavior trees, and advanced planning algorithms. This project implements a complete pipeline for autonomous exploration including 3D mapping, next-best-view selection, and path execution.

## Features

- **Autonomous Exploration**: 360° scanning and intelligent exploration using behavior trees
- **3D Mapping**: Real-time point cloud processing and OctoMap generation
- **Next Best View (NBV)**: Sampling-based algorithm for optimal viewpoint selection
- **Path Planning**: RRT-based path planning with obstacle avoidance
- **Path Following**: Multiple controller options (PID, Pure Pursuit)
- **Simulation**: Integrated with Stonefish simulator for testing
- **Real-time Visualization**: RViz integration for monitoring and debugging

## Dependencies

### System Requirements
- Ubuntu 18.04/20.04
- ROS Noetic
- Python 3.x

### ROS Packages
```bash
sudo apt update
sudo apt install -y \
    ros-$ROS_DISTRO-octomap-server \
    ros-$ROS_DISTRO-depth-image-proc \
    ros-$ROS_DISTRO-pcl-ros \
    ros-$ROS_DISTRO-tf2-ros \
    ros-$ROS_DISTRO-robot-state-publisher \
    ros-$ROS_DISTRO-topic-tools \
    ros-$ROS_DISTRO-nodelet \
    ros-$ROS_DISTRO-geometry-msgs \
    ros-$ROS_DISTRO-nav-msgs \
    ros-$ROS_DISTRO-sensor-msgs \
    ros-$ROS_DISTRO-visualization-msgs
```

### Python Dependencies
```bash
pip3 install \
    numpy \
    py-trees \
    scipy \
    matplotlib
```

### Additional Dependencies
- **Stonefish Simulator**: Required for simulation
  ```bash
  # Follow installation guide at: https://github.com/patrykcieslak/stonefish_ros
  ```

## Installation

1. **Clone the repository**:
   ```bash
   cd ~/catkin_ws/src
   git clone https://github.com/mfa006/path_planning_project.git  (private)
   cd path_planning_project/
   pip install -e .
   ```

2. **Install dependencies**:
  # Follow dependencies installation guide.

3. **Build the package**:
   ```bash
   cd ~/catkin_ws
   catkin_make
   source devel/setup.bash
   ```

4. **Make scripts executable**:
   ```bash
   cd ~/catkin_ws/src/path_planning_project
   chmod +x scripts/*.py
   chmod +x pp_behaviors/*.py
   chmod +x pp_controllers/*.py
   ```

## Usage

### Simulation Mode

1. **Launch the simulation environment**:
   ```bash
   roslaunch hands_on_planning_project simulation.launch
   ```

2. **Start the exploration behavior tree**:
   ```bash
   rosrun hands_on_planning_project explore_tree_node.py
   ```

### Real Robot Mode

1. **Launch with real robot**:
   ```bash
   roslaunch hands_on_planning_project octomap.launch
 
   ```

2. **Start exploration**:
   ```bash
   rosrun hands_on_planning_project explore_tree_node.py
   ```
 
 

#### 1. Point Cloud Processing Pipeline
- **depth_image_proc**: Converts depth images to point clouds
- **cloud_filter_node**: Filters point clouds within optimal camera range
- **octomap_server**: Builds 3D occupancy maps and 2D projected grids

#### 2. Behavior Tree Architecture
```
Root
└── Loop (Repeat 20x)
    └── Explore Sequence
        ├── Scan (360° rotation)
        ├── Retry Until Success
        │   └── FindNBV + PlanPath Sequence
        │       ├── FindNBV (Next Best View selection)
        │       └── PlanPath (RRT-based planning)
        └── FollowPath (Path execution)
```

#### 3. Navigation Stack
- **RRT Planner**: Rapidly-exploring Random Tree path planning
- **PID Controller**: Simple waypoint following
- **Pure Pursuit Controller**: Advanced path following with lookahead (Incomplete)
- **Differential Drive Controller**: Low-level motor control

### Key Algorithms

#### Next Best View (NBV)
- Samples candidate viewpoints around current position
- Scores based on visibility of unknown/contour voxels
- Weighted scoring: `w_d * distance + w_f * field_of_view + w_ct * coverage`
- Default weights: (0.1, 0.55, 0.35)

#### Path Planning
- RRT-based planning with obstacle avoidance
- Dynamic replanning when paths become invalid
- Goal proximity threshold: 0.3m
- Robot radius consideration: 0.1-0.2m

## Configuration

### Key Parameters

#### Point Cloud Processing (`config/pc_config.yaml`)
```yaml
filter_field_name: z
filter_limit_min: 0.1
filter_limit_max: 2.0
```

#### OctoMap Settings
- Resolution: 0.01m (simulation) / 0.03m (real)
- Max range: 1.5m (simulation) / 2.0m (real)
- Occupancy thresholds: min=0.12, max=0.97, threshold=0.9

#### Behavior Tree Parameters
- Scan duration: 0.5s per measurement
- Scan frequency: Every 72° (5 measurements per rotation)
- Retry attempts: 3 per failed goal
- Loop iterations: 20 exploration cycles

## ROS Topics

### Input Topics
- `/turtlebot/kobuki/odom` - Robot odometry
- `/turtlebot/kobuki/realsense/depth/image_rect_raw` - Depth images
- `/turtlebot/kobuki/realsense/depth/camera_info` - Camera parameters

### Output Topics
- `/turtlebot/kobuki/commands/velocity` - Velocity commands
- `/projected_map` - 2D occupancy grid
- `/octomap_binary` - 3D octree map
- `/turtlebot/planned_path` - Planned trajectory
- `/nbv_selected_pose` - Selected next best view

### Visualization Topics
- `/turtlebot/rrt_tree` - RRT tree markers
- `/nbv_candidates_data` - NBV candidate poses
- `/pure_pursuit/lookahead_point` - Controller lookahead point

## Troubleshooting

### Common Issues

1. **"No map available"**:
   - Ensure octomap_server is running
   - Check point cloud topics are publishing
   - Verify camera calibration

2. **"Path planning failed"**:
   - Check for sufficient free space
   - Verify goal is reachable
   - Adjust robot radius parameter

3. **"Behavior tree stuck in RUNNING"**:
   - Check all required topics are publishing
   - Verify tf transforms are available
   - Monitor blackboard goal state

### Debug Commands
```bash
# Check active topics
rostopic list

# Monitor behavior tree status
rostopic echo /behavior_tree_status

# Visualize point clouds
rosrun rviz rviz -d $(rospack find hands_on_planning_project)/rviz/exploration.rviz

# Check tf tree
rosrun tf view_frames
```

## Development

### Package Structure
```
path_planning_project/
├── scripts/                    # Executable programs
│   ├── explore_tree_node.py   # Main behavior tree node
│   └── turtlebot_online_path_planning_node.py
├── pp_behaviors/              # Behavior tree behaviors
│   ├── Explore.py            # 360° scanning behavior
│   ├── FindNBV.py            # Next best view selection
│   ├── PlanPath.py           # Path planning behavior
│   └── FollowPath.py         # Path following behavior
├── pp_controllers/           # Robot controllers
│   ├── PidController.py      # PID waypoint controller
│   ├── PurePursuitController.py # Pure pursuit controller
│   └── diff_drive_controller.py # Differential drive
├── planners/                 # Planning algorithms
├── launch/                   # Launch files
├── config/                   # Configuration files
└── rviz/                    # RViz configurations
```

### Extending the System

#### Adding New Behaviors
1. Create new behavior class inheriting from `py_trees.behaviour.Behaviour`
2. Implement `setup()`, `initialise()`, `update()`, and `terminate()` methods
3. Add to behavior tree in `explore_tree_node.py`

#### Adding New Controllers
1. Implement controller class with `update()` method
2. Add to `pp_controllers/__init__.py`
3. Integrate in `FollowPath.py`

#### Customizing NBV Algorithm
- Modify scoring weights in `FindNBV.py`
- Adjust sampling parameters (`nb_samples`, `max_sample_radius`)
- Implement custom scoring functions in `planners/NextBestView.py`

## Contributors

- Muhammad Faran Akram (u1999088@campus.udg.edu)
- Solomon Chibuzo Nwafor (u1999124@campus.udg.edu)  
- Enis Hidri (u1999254@campus.udg.edu)

## Demo Video

Watch the autonomous exploration system in action:
[![Demo Video]](https://drive.google.com/file/d/1n1Vob8mzucANEWsZiZbO9zLKj_s40AbR/view?usp=sharing)



