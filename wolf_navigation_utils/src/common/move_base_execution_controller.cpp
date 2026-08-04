#include <wolf_navigation_utils/move_base_execution_controller.h>
#include <wolf_navigation_utils/common/common.h>
#include <cmath>

namespace wolf_navigation_utils {

MoveBaseExecutionController::MoveBaseExecutionController(const ros::NodeHandle& nh, const std::string& action_name)
  : nh_(nh)
  , action_name_(action_name)
  , execution_id_("")
  , goal_revision_(0)
  , cancel_generation_(0)
  , phase_("Idle")
  , active_task_name_("")
  , stop_requested_(false)
  , stop_cancel_gen_(0)
  , goal_reached_(false)
  , goal_aborted_(false)
  , goal_cancelled_(false)
  , goal_changed_(false)
  , xy_tolerance_(0.05)
  , yaw_tolerance_(0.05)
  , execution_counter_(0)
{
  move_base_ = std::make_shared<MoveBaseClient>(action_name_, true);
  status_pub_ = nh_.advertise<wolf_msgs::NavigationExecutionStatus>("navigation_execution_status", 10, true);
  caps_srv_ = nh_.advertiseService("get_navigation_capabilities", &MoveBaseExecutionController::getCapabilitiesCB, this);
}

MoveBaseExecutionController::~MoveBaseExecutionController()
{
}

void MoveBaseExecutionController::setTolerances(double xy_tol, double yaw_tol)
{
  std::lock_guard<std::mutex> lock(mtx_);
  xy_tolerance_ = xy_tol;
  yaw_tolerance_ = yaw_tol;
}

bool MoveBaseExecutionController::isSameGoal(const move_base_msgs::MoveBaseGoal& g1, const move_base_msgs::MoveBaseGoal& g2) const
{
  if (g1.target_pose.header.frame_id != g2.target_pose.header.frame_id)
    return false;

  double dx = g1.target_pose.pose.position.x - g2.target_pose.pose.position.x;
  double dy = g1.target_pose.pose.position.y - g2.target_pose.pose.position.y;
  double dist_xy = std::sqrt(dx * dx + dy * dy);
  if (dist_xy > xy_tolerance_)
    return false;

  double yaw1 = getPoseYaw(g1.target_pose.pose);
  double yaw2 = getPoseYaw(g2.target_pose.pose);
  double dyaw = std::abs(yaw1 - yaw2);
  while (dyaw > M_PI)
    dyaw -= 2.0 * M_PI;
  dyaw = std::abs(dyaw);
  if (dyaw > yaw_tolerance_)
    return false;

  return true;
}

bool MoveBaseExecutionController::sendGoal(const move_base_msgs::MoveBaseGoal& goal, const std::string& task_name)
{
  std::lock_guard<std::mutex> lock(mtx_);

  if (isSameGoal(goal, current_goal_) && (phase_ == "Active" || phase_ == "Starting" || phase_ == "Accepted"))
  {
    goal_changed_ = false;
    return false;
  }

  if (execution_id_.empty() || phase_ == "Idle" || phase_ == "Succeeded" || phase_ == "Cancelled" || phase_ == "Failed")
  {
    execution_counter_++;
    execution_id_ = "exec_" + std::to_string(ros::Time::now().toNSec()) + "_" + std::to_string(execution_counter_);
  }

  goal_revision_++;
  uint64_t rev = goal_revision_;

  current_goal_ = goal;
  active_task_name_ = task_name;
  phase_ = "Starting";
  stop_requested_ = false;
  goal_reached_ = false;
  goal_reached_rev_ = 0;
  goal_aborted_ = false;
  goal_aborted_rev_ = 0;
  goal_cancelled_ = false;
  goal_cancelled_rev_ = 0;
  goal_changed_ = true;

  if (move_base_)
  {
    move_base_->sendGoal(
      goal,
      [this, rev](const actionlib::SimpleClientGoalState& state, const move_base_msgs::MoveBaseResultConstPtr& result) {
        this->doneCb(rev, state, result);
      },
      [this, rev]() {
        this->activeCb(rev);
      },
      [this, rev](const move_base_msgs::MoveBaseFeedbackConstPtr& feedback) {
        this->feedbackCb(rev, feedback);
      }
    );
  }

  publishStatus();
  return true;
}

void MoveBaseExecutionController::cancelActive(uint64_t cancel_gen, uint64_t target_revision)
{
  std::lock_guard<std::mutex> lock(mtx_);

  // A delayed stop that targets a goal revision which is no longer current
  // must never cancel the goal that replaced it.
  if (target_revision != 0 && target_revision != goal_revision_)
    return;

  // A stale caller-supplied generation must never overwrite the current one.
  if (cancel_gen != 0 && cancel_gen < cancel_generation_)
    return;

  // Already stopping for this generation: a repeated default cancel (or an
  // explicit re-cancel of the same generation) must not advance the generation
  // or reissue cancelGoal().
  if (phase_ == "Stopping" && stop_cancel_gen_ == cancel_generation_ &&
      (cancel_gen == 0 || cancel_gen == stop_cancel_gen_))
    return;

  if (cancel_gen == 0)
    cancel_generation_++;
  else
    cancel_generation_ = cancel_gen;

  if (phase_ == "Idle" || phase_ == "Cancelled" || phase_ == "Succeeded" || phase_ == "Failed")
    return;

  stop_requested_ = true;
  stop_cancel_gen_ = cancel_generation_;
  phase_ = "Stopping";

  if (move_base_)
  {
    move_base_->cancelGoal();
  }

  publishStatus();
}

void MoveBaseExecutionController::reset()
{
  std::lock_guard<std::mutex> lock(mtx_);

  if (move_base_)
  {
    move_base_->cancelAllGoals();
  }

  // Invalidate any in-flight callbacks from the previous goal so a late
  // doneCb/activeCb can never overwrite the Idle phase.
  goal_revision_++;

  phase_ = "Idle";
  execution_id_ = "";
  current_goal_ = move_base_msgs::MoveBaseGoal();
  stop_requested_ = false;
  stop_cancel_gen_ = 0;
  goal_reached_ = false;
  goal_reached_rev_ = 0;
  goal_aborted_ = false;
  goal_aborted_rev_ = 0;
  goal_cancelled_ = false;
  goal_cancelled_rev_ = 0;
  goal_changed_ = false;

  publishStatus();
}

void MoveBaseExecutionController::activeCb(uint64_t revision)
{
  std::lock_guard<std::mutex> lock(mtx_);
  if (revision != goal_revision_)
    return;

  // Never regress an in-progress stop (or any terminal phase) back to Active.
  if (phase_ == "Starting" || phase_ == "Accepted")
  {
    phase_ = "Active";
    publishStatus();
  }
}

void MoveBaseExecutionController::feedbackCb(uint64_t revision, const move_base_msgs::MoveBaseFeedbackConstPtr& /*feedback*/)
{
  std::lock_guard<std::mutex> lock(mtx_);
  if (revision != goal_revision_)
    return;
}

void MoveBaseExecutionController::doneCb(uint64_t revision, const actionlib::SimpleClientGoalState& state, const move_base_msgs::MoveBaseResultConstPtr& /*result*/)
{
  std::lock_guard<std::mutex> lock(mtx_);

  if (revision != goal_revision_)
  {
    ROS_DEBUG("[MoveBaseExecutionController] Stale done callback for revision %lu (current %lu)", revision, goal_revision_);
    return;
  }

  // Honor the natural action result. A stop request is not a reason to report
  // Cancelled for a goal that actually succeeded or failed: the backend state
  // is the authoritative terminal outcome.
  stop_requested_ = false;
  stop_cancel_gen_ = 0;

  if (state == actionlib::SimpleClientGoalState::SUCCEEDED)
  {
    phase_ = "Succeeded";
    goal_reached_ = true;
    goal_reached_rev_ = goal_revision_;
  }
  else if (state == actionlib::SimpleClientGoalState::PREEMPTED)
  {
    phase_ = "Cancelled";
    goal_cancelled_ = true;
    goal_cancelled_rev_ = goal_revision_;
  }
  else
  {
    phase_ = "Failed";
    goal_aborted_ = true;
    goal_aborted_rev_ = goal_revision_;
  }

  publishStatus();
}

bool MoveBaseExecutionController::isGoalReached() const
{
  std::lock_guard<std::mutex> lock(mtx_);
  return goal_reached_ && goal_reached_rev_ == goal_revision_;
}

bool MoveBaseExecutionController::isGoalAborted() const
{
  std::lock_guard<std::mutex> lock(mtx_);
  return goal_aborted_ && goal_aborted_rev_ == goal_revision_;
}

bool MoveBaseExecutionController::isGoalCancelled() const
{
  std::lock_guard<std::mutex> lock(mtx_);
  return goal_cancelled_ && goal_cancelled_rev_ == goal_revision_;
}

bool MoveBaseExecutionController::isGoalChanged() const
{
  std::lock_guard<std::mutex> lock(mtx_);
  return goal_changed_;
}

std::string MoveBaseExecutionController::getExecutionId() const
{
  std::lock_guard<std::mutex> lock(mtx_);
  return execution_id_;
}

uint64_t MoveBaseExecutionController::getGoalRevision() const
{
  std::lock_guard<std::mutex> lock(mtx_);
  return goal_revision_;
}

uint64_t MoveBaseExecutionController::getCancelGeneration() const
{
  std::lock_guard<std::mutex> lock(mtx_);
  return cancel_generation_;
}

std::string MoveBaseExecutionController::getPhase() const
{
  std::lock_guard<std::mutex> lock(mtx_);
  return phase_;
}

move_base_msgs::MoveBaseGoal MoveBaseExecutionController::getCurrentGoal() const
{
  std::lock_guard<std::mutex> lock(mtx_);
  return current_goal_;
}

bool MoveBaseExecutionController::getCapabilitiesCB(wolf_msgs::GetNavigationCapabilities::Request& /*req*/,
                                                    wolf_msgs::GetNavigationCapabilities::Response& res)
{
  res.protocol_version = 1;
  res.supported_mode = "ReplaceActiveGoal";
  res.success = true;
  res.message = "WOLF MoveBaseExecutionController active";
  return true;
}

void MoveBaseExecutionController::publishStatus()
{
  wolf_msgs::NavigationExecutionStatus msg;
  msg.header.stamp = ros::Time::now();
  msg.execution_id = execution_id_;
  msg.goal_revision = goal_revision_;
  msg.cancel_generation = cancel_generation_;
  msg.phase = phase_;
  msg.task_name = active_task_name_;
  msg.current_goal = current_goal_.target_pose;
  status_pub_.publish(msg);
}

} // namespace wolf_navigation_utils
