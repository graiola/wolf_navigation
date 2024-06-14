# wolf_navigation: a navigation stack for the whole-body locomotion framework for quadruped robots (WoLF)

This package contains the navigation stack that can be used in combination with [WoLF](https://github.com/graiola/wolf-setup).

For a quick demo check out our docker container [here](https://github.com/graiola/wolf-setup#demos) or the following videos with a Unitree Go1 robot autonomously navigating and exploring our lab:

<div align="center">
	<a href="https://youtu.be/aB8KpeUhPTM"> <img src="docs/imgs/go1_waypoints.png" width="300" height="200" /> </a>
	<a href="https://youtu.be/Al37m3KcpcM"> <img src="docs/imgs/go1_exploring.png" width="300" height="200" /> </a>
</div>

## Authors:

Gennaro Raiola, Federico Rollo, Andrea Zunino.

## Features:

The package provides the following features:

1. **Indoor and outdoor navigation** based on SLAM and GPS localization respectively.
2. **Tasks scheduling and execution**:
	* **GoTo** command to send the robot to a specific location, can be expressed either as a local reference and/or GPS coordinates.
	* **Homing** procedure to get the robot back to a default position in the map.
	* **Exploration** and mapping of unknown enviroments.
	* **Waypoints** navigation and patrolling.

### 1. Indoor and outdoor navigation:

<div align="center">
<img src="docs/imgs/spot_nav.png" width="500" height="300" />
</div>

You can select to perform indoor our outdoor navigation with the following command:

```
roslaunch wolf_navigation_utils wolf_navigation.launch type:=[indoor/outdoor]
```

For the indoor navigation, the robot relies on the localization provided by the SLAM algorithm. By default it uses `gmapping` but it is possible to select other SLAM algorithms such as `slam_toolbox` and `hector_mapping` with the following command:

```
roslaunch wolf_navigation_utils wolf_navigation.launch type:=indoor slam:=[gmapping/slam_toolbox/hector_mapping]
```
The outdoor navigation relies instead on the GPS signal for localization. 

To activate or deactivate the mapping of the enviroment use the following command (valid both for the indoor and outdoor navigation):

```
roslaunch wolf_navigation_utils wolf_navigation.launch mapping:=[true/false]
```

In case you want to perform only localization in a known map, you can disable mapping and load a specific map for navigation with:

```
roslaunch wolf_navigation_utils wolf_navigation.launch mapping:=false map_file:=MAP_FILE
```

For a better understanding of the various launch arguments please refer to the main launch file [wolf_navigation.launch](https://github.com/graiola/wolf_navigation/blob/master/wolf_navigation_utils/launch/wolf_navigation.launch).

### 2. Tasks:

`wolf_navigation` gives the possibility to create different navigation tasks as plugin libraries that can be loaded at run time. Each task adheres to a common virtual interface defined by a `task_interface`. This interface defines a basic API with the ROS world (services and GUI) and a state machine that manages the task execution:

<div align="center">
<img src="docs/imgs/state_machine.png" width="500" height="300" />
</div>

The various tasks are loaded into the `task_manager` which manages their execution based on their priority.
Therefore, a higher priority task can preempt a lower priority task without user intervention.
The default tasks loaded by the manager are defined in `./task_interface/params/plugins.yaml`. We provide the following default tasks: `goto, homing, exploration and waypoints`.

#### GoTo:

A straightforward task that directly interfaces with `move_base` to send goals in both map and GPS coordinate frames.

#### Homing:

The homing task is used to define a home position on the map. This position can be used to move the robot back if a certain condition is triggered, e.g. when the battery level drops below a certain threshold. When navigation is started, the home position is set as the starting robot position w.r.t the map frame.
By default, this task is set to a higher priority.

<div align="center">
<img src="docs/imgs/homing.png" width="500" height="300" />
</div>

#### Exploration:

The exploration task is based on the the ROS package [explore_lite](http://wiki.ros.org/explore_lite) by Jiri Horner. With this task the robot will greedly explore its environment until no frontiers can be found. When the exploration is over (i.e. no more frontiers are available to explore) the map is saved and it can be used later to navigate in the explored map.

<div align="center">
<img src="docs/imgs/exploration.png" width="500" height="300" />
</div>

#### Waypoints:

The waypoints task allows the user to define a series of waypoints for the robot to follow. Waypoints are represented by interactive markers that can be used to: 1) define the position and orientation of the waypoint in the map, 2) the time the robot has to stop when the waypoint is reached. Furthermore, it is possible to have the robot perform a patrolling routine between waypoints.

<div align="center">
<img src="docs/imgs/waypoints.png" width="500" height="300" />
</div>

## Dependencies:

### WoLF dependencies:

If you want to use this package in combination with `wolf_controller`, please follow these [instructions](https://github.com/graiola/wolf-setup#system-installation-for-ubuntu-1804---2004). You can also run `wolf_navigation` without `wolf_controller`, in this case you may need to clone and compile the following packages:

- [wolf_rviz_plugin](https://github.com/graiola/wolf_rviz_plugin) to use interactive markers for waypoints and homing position.
- [rt_gui](https://github.com/graiola/rt_gui) to activate the `wolf_panel` in rviz.
- [wolf_gazebo_resources](https://github.com/graiola/wolf_gazebo_resources) to select the gazebo environment in which to navigate.
- [wolf_descriptions](https://github.com/graiola/wolf_descriptions) for the robot descriptions.

#### Note:

If you don't have the `wolf_controller` you can still run the navigation by providing your own controller and launching:

```
roslaunch wolf_navigation_utils wolf_navigation.launch launch_controller:=false
```

be sure to remap the topic `/cmd_vel` required by `move_base` to the one provided by your own controller.

### ROS dependencies:

To install the required ROS dependencies use the following command:

```
sudo apt-get install ros-${ROS_DISTRO}-pointcloud-to-laserscan  \
                     ros-${ROS_DISTRO}-velodyne-laserscan       \
                     ros-${ROS_DISTRO}-velodyne-pointcloud      \
                     ros-${ROS_DISTRO}-velodyne-gazebo-plugins  \
                     ros-${ROS_DISTRO}-velodyne-description     \
                     ros-${ROS_DISTRO}-hector-mapping           \
                     ros-${ROS_DISTRO}-hector-gazebo-plugins    \
                     ros-${ROS_DISTRO}-move-base                \
                     ros-${ROS_DISTRO}-move-base-flex           \
                     ros-${ROS_DISTRO}-global-planner           \
                     ros-${ROS_DISTRO}-dwa-local-planner        \
                     ros-${ROS_DISTRO}-teb-local-planner        \
                     ros-${ROS_DISTRO}-map-server               \
                     ros-${ROS_DISTRO}-amcl                     \
                     ros-${ROS_DISTRO}-gmapping                 \
                     ros-${ROS_DISTRO}-costmap-converter        \
                     ros-${ROS_DISTRO}-costmap-2d               \
                     ros-${ROS_DISTRO}-robot-localization       \
                     ros-${ROS_DISTRO}-pcl-ros                  \
                     ros-${ROS_DISTRO}-pcl-conversions          \
                     ros-${ROS_DISTRO}-rviz-satellite           \
                     ros-${ROS_DISTRO}-gazebo-plugins           \
                     ros-${ROS_DISTRO}-sparse-bundle-adjustment \
                     ros-${ROS_DISTRO}-fuse-loss                \
                     ros-${ROS_DISTRO}-slam-toolbox             \
                     ros-${ROS_DISTRO}-slam-toolbox-msgs        \
                     ros-${ROS_DISTRO}-slam-toolbox-rviz        \
                     ros-${ROS_DISTRO}-srdfdom                  \
                     ros-${ROS_DISTRO}-tf-remapper-cpp          \
                     ros-${ROS_DISTRO}-rtabmap-ros              \
                     ros-${ROS_DISTRO}-rtabmap-slam             \
                     ros-${ROS_DISTRO}-realtime-tools           \
                     -y
```

### Velodyne gpus dependencies for gazebo:

To enable the velodyne simulation using the gpu with gazebo type the following commands in the terminal: 
```
sudo sh -c 'echo "deb http://packages.osrfoundation.org/gazebo/ubuntu $(lsb_release -sc) main" > /etc/apt/sources.list.d/gazebo-stable.list'
sudo apt-key adv --keyserver keyserver.ubuntu.com --recv-keys D2486D2DD83DB69272AFE98867170598AF249743
```
```
sudo apt update &&  sudo apt upgrade -y
```
