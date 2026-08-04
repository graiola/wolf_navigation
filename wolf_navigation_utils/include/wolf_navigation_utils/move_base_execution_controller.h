#ifndef WOLF_NAVIGATION_UTILS_MOVE_BASE_EXECUTION_CONTROLLER_H
#define WOLF_NAVIGATION_UTILS_MOVE_BASE_EXECUTION_CONTROLLER_H

#include <string>
#include <memory>
#include <mutex>
#include <atomic>
#include <ros/ros.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <actionlib/client/simple_action_client.h>
#include <wolf_msgs/NavigationExecutionStatus.h>
#include <wolf_msgs/GetNavigationCapabilities.h>

namespace wolf_navigation_utils {

typedef actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> MoveBaseClient;

class MoveBaseExecutionController {
public:
  typedef std::shared_ptr<MoveBaseExecutionController> Ptr;

  MoveBaseExecutionController(const ros::NodeHandle& nh, const std::string& action_name = "move_base");
  ~MoveBaseExecutionController();

  // Primary execution interface
  bool sendGoal(const move_base_msgs::MoveBaseGoal& goal, const std::string& task_name = "");
  // Cancel the current execution. `cancel_gen` is the caller-visible cancel
  // generation: 0 advances the generation, a stale (lower) caller-supplied
  // generation is ignored. `target_revision` optionally ties the stop to a
  // specific goal revision: a stop targeting a revision that is no longer
  // current is a no-op and can never cancel the goal that replaced it.
  void cancelActive(uint64_t cancel_gen = 0, uint64_t target_revision = 0);
  void reset();

  // Queries
  bool isGoalReached() const;
  bool isGoalAborted() const;
  bool isGoalCancelled() const;
  bool isGoalChanged() const;

  std::string getExecutionId() const;
  uint64_t getGoalRevision() const;
  uint64_t getCancelGeneration() const;
  std::string getPhase() const;
  move_base_msgs::MoveBaseGoal getCurrentGoal() const;

  // Tolerances
  void setTolerances(double xy_tol, double yaw_tol);
  double getXyTolerance() const { return xy_tolerance_; }
  double getYawTolerance() const { return yaw_tolerance_; }

  // Capability advertisement service handler
  bool getCapabilitiesCB(wolf_msgs::GetNavigationCapabilities::Request& req,
                         wolf_msgs::GetNavigationCapabilities::Response& res);

  // Status publisher
  void publishStatus();

  // Access underlying action client if needed
  std::shared_ptr<MoveBaseClient> getActionClient() { return move_base_; }

  // Helper goal comparison
  bool isSameGoal(const move_base_msgs::MoveBaseGoal& g1, const move_base_msgs::MoveBaseGoal& g2) const;

private:
  void activeCb(uint64_t revision);
  void feedbackCb(uint64_t revision, const move_base_msgs::MoveBaseFeedbackConstPtr& feedback);
  void doneCb(uint64_t revision, const actionlib::SimpleClientGoalState& state, const move_base_msgs::MoveBaseResultConstPtr& result);

  ros::NodeHandle nh_;
  std::string action_name_;
  std::shared_ptr<MoveBaseClient> move_base_;
  ros::Publisher status_pub_;
  ros::ServiceServer caps_srv_;

  mutable std::mutex mtx_;

  std::string execution_id_;
  uint64_t goal_revision_{0};
  uint64_t cancel_generation_{0};
  std::string phase_{"Idle"};
  std::string active_task_name_;

  move_base_msgs::MoveBaseGoal current_goal_;
  move_base_msgs::MoveBaseGoal prev_sent_goal_;

  bool stop_requested_{false};
  uint64_t stop_cancel_gen_{0};

  bool goal_reached_{false};
  uint64_t goal_reached_rev_{0};
  bool goal_aborted_{false};
  uint64_t goal_aborted_rev_{0};
  bool goal_cancelled_{false};
  uint64_t goal_cancelled_rev_{0};
  bool goal_changed_{false};

  double xy_tolerance_{0.05};
  double yaw_tolerance_{0.05};

  uint64_t execution_counter_{0};
};

} // namespace wolf_navigation_utils

#endif
