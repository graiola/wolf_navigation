# wolf_navigation: a navigation stack for the whole-body locomotion framework for quadruped robots (WoLF)

This package contains the navigation stack that can be used in combination with [WoLF](https://github.com/graiola/wolf-setup). For a quick demo check out our docker container available [here](https://github.com/graiola/wolf-setup#demos).

## Features:

The package provides the following features:

1. **Navigation and localization** in known and unknown enviroments.
2. **Tasks scheduling and execution**:
	* **Homing** procedure to get the robot back to a default position in the map.
	* **Exploration** of unknown enviroments.
	* **Waypoints** navigation and patroling.

### 1. Navigation and localization:

<div align="center">
<img src="docs/imgs/spot_nav.png" width="500" height="300" />
</div>

To perform navigation in a known enviroment you need a map already created and saved in the map folder located in `/wolf_navigation_utils/maps`.

To launch the navigation in the saved map type in the terminal:

```
roslaunch wolf_navigation_utils wolf_navigation.launch mapping:=false world_name:=MAP_FILE
```

otherwise, to perform navigation in an unknown enviroment: 

```
roslaunch wolf_navigation_utils wolf_navigation.launch
```

### 2. Tasks:

WoLF navigation gives the possibility to create different navigation tasks as plugin libraries that can be loaded at run time. Each task adheres to a common virtual interface defined by a `task_interface`. This interface defines a basic API with the ROS world (services and GUI) and a state machine that manages the task execution:

XXX

The various tasks are loaded into the `task_manager` which manages their execution based on their priority.
Therefore, a higher priority task can preempt a lower priority task without user intervention.
The default tasks loaded by the manager are defined in `/task_interface/params/plugins.yaml`. We provide the following tasks as default: `homing, exploration and waypoints`.

#### Homing:

The homing task is used to define a home position on the map. This position can be used to move the robot back if a certain condition is triggered, e.g. when the battery level drops below a certain threshold. When navigation is started, the home position is defined as the starting robot position w.r.t the map frame.
By default, this task is set to a higher priority.

XXX

#### Exploration:

XXX

#### Waypoints:

XXX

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

be sure to remap the `/cmd_vel` from `move_base` to your own controller.

### ROS dependencies:

To install the required ros dependencies use the following command:

```
sudo apt-get install ros-${ROS_DISTRO}-pointcloud-to-laserscan \
                     ros-${ROS_DISTRO}-velodyne-laserscan      \
                     ros-${ROS_DISTRO}-velodyne-pointcloud     \
                     ros-${ROS_DISTRO}-velodyne-gazebo-plugins \
                     ros-${ROS_DISTRO}-velodyne-description    \
                     ros-${ROS_DISTRO}-hector-mapping          \
                     ros-${ROS_DISTRO}-move-base               \
                     ros-${ROS_DISTRO}-global-planner          \
                     ros-${ROS_DISTRO}-dwa-local-planner       \
                     ros-${ROS_DISTRO}-teb-local-planner       \
                     ros-${ROS_DISTRO}-map-server              \
                     ros-${ROS_DISTRO}-amcl                    \
                     ros-${ROS_DISTRO}-gmapping                \
                     ros-${ROS_DISTRO}-costmap-converter       \
                     ros-${ROS_DISTRO}-costmap-2d              \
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
