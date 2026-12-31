# wolf_navigation

Independent navigation and task components, including go-to, homing, exploration, waypoint execution and navigation utilities.

**Distribution boundary:** this repository is not selected by the maintained
[WoLF meta-repository](https://github.com/graiola/wolf) and is not included in
the supported Ubuntu 24.04 / ROS 2 Jazzy / Gazebo Harmonic application image.

The maintained WoLF graph provides locomotion only. Tactix uses its Nav2 UGV provider for navigation, localization and command ownership. This separate repository is not an installed navigation service of the supported image.

Authors: Gennaro Raiola, Federico Rollo and Andrea Zunino. The [map annotation interface](wolf_navigation_utils/README.md) and [execution-controller reference](docs/move_base_execution_controller.md) describe this repository's own source contracts, not the current WoLF distribution.

For the coordinated current distribution, component ownership and installation,
use [WoLF](https://github.com/graiola/wolf) and
[wolf-setup](https://github.com/graiola/wolf-setup).
