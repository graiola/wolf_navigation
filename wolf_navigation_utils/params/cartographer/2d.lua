include "map_builder.lua"
include "trajectory_builder.lua"

--The result of cartographer is included in the transform from map_frame to published_frame.
--Cartographer will always try to maintain such a transform. For example, if your robot has an odometer,
--you should set published_frame to the frame of odometer and the tf tree will look like map_frame -(cartographer)-> odom_frame(published_frame) -(odometer node)-> base_link. Otherwise, you might want to choose base_link as your published_frame and your tf tree will be something more simple like map_frame -(cartographer)-> base_link(published_frame).
--Finally, if provide_odom_frame is set, cartographer will publish tf transform from odom_frame to published_frame.
--It would be very useful when the odometer node didn't publish tf message itself.

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  tracking_frame = "base_stabilized",
  published_frame = "odom",
  odom_frame = "odom",
  provide_odom_frame = false,
  publish_frame_projected_to_2d = false,
  use_odometry = true,
  use_nav_sat = false,
  use_landmarks = false,
  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 0,
  lookup_transform_timeout_sec = 0.2,
  submap_publish_period_sec = 0.3,
  pose_publish_period_sec = 5e-3,
  trajectory_publish_period_sec = 30e-3,
  rangefinder_sampling_ratio = 1.,
  odometry_sampling_ratio = 1.,
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 1.,
  landmarks_sampling_ratio = 1.,
}

MAP_BUILDER.use_trajectory_builder_2d = true


return options
