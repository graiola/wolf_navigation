/*
 * Copyright (C) 2022 Gennaro Raiola
 * Author: Gennaro Raiola
 * email:  gennaro.raiola@gmail.com
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Lesser General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public License
 * along with this program. If not, see <http://www.gnu.org/licenses/>
 *
*/

#ifndef TASK_HOMING
#define TASK_HOMING

#include <task_interface/task_interface.h>
#include <wolf_navigation_utils/common/navpoint.h>
#include <tf2_ros/transform_listener.h>
#include <geometry_msgs/TransformStamped.h>
#include <sensor_msgs/BatteryState.h>
#include <std_msgs/Float32.h>
#include <wolf_msgs/SetPoseStamped.h>
#include <pluginlib/class_list_macros.h>

namespace task_homing {

class TaskHoming : public task_interface::Task
{

public:

  typedef boost::shared_ptr<TaskHoming> Ptr;

  TaskHoming() {}
  virtual ~TaskHoming() override;

  virtual void init(const ros::NodeHandle& nh, unsigned int priority, task_interface::TaskManager* task_manager, const std::string& task_name = "task_homing") override;

protected:

  virtual void onIdle() override;
  virtual void onPaused() override;
  virtual void onRunning() override;
  virtual void onFinished() override;

  virtual void entryIdle() override;
  virtual void entryPaused() override;
  virtual void entryRunning() override;
  virtual void entryFinished() override;

  virtual bool canStart(std::string& reason) const override;

private:

  void batteryStateCallback(const sensor_msgs::BatteryState::ConstPtr& msg);
  void batteryLevelCallback(const std_msgs::Float32::ConstPtr& msg);

  void addHomeCallback(const geometry_msgs::PoseStamped& home);
  bool setHomeCB(wolf_msgs::SetPoseStampedRequest& req, wolf_msgs::SetPoseStampedResponse& res);
  bool hasValidHomePose(const geometry_msgs::PoseStamped& home, std::string& reason) const;
  bool setHome(const geometry_msgs::PoseStamped& home, std::string& reason);
  void publishHomePoseTimerCallback(const ros::TimerEvent& event);

  std::string battery_level_visual_;
  double battery_level_trigger_;
  std::atomic<double> battery_level_;
  bool battery_control_;

  ros::Subscriber battery_state_sub_;
  ros::Subscriber battery_level_sub_;
  ros::Subscriber add_home_sub_;
  ros::Publisher home_pose_pub_;
  ros::ServiceServer set_home_srv_;
  ros::Timer home_pose_pub_timer_;

  bool has_home_pose_;
  geometry_msgs::PoseStamped home_pose_msg_;

  bool initial_home_set_;
  Navpoint::Ptr home_;

  std::shared_ptr<interactive_markers::InteractiveMarkerServer> interactive_marker_server_;

};

} // namespace

PLUGINLIB_EXPORT_CLASS(task_homing::TaskHoming, task_interface::Task)

#endif
