#include <gtest/gtest.h>
#include <ros/ros.h>
#include <condition_variable>
#include <mutex>
#include <actionlib/server/simple_action_server.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <wolf_navigation_utils/move_base_execution_controller.h>
#include <wolf_msgs/GetNavigationCapabilities.h>
#include <wolf_msgs/NavigationExecutionStatus.h>

namespace wolf_navigation_utils {
namespace test {

class FakeMoveBaseServer {
public:
  FakeMoveBaseServer(ros::NodeHandle& nh, const std::string& name)
    : as_(nh, name, boost::bind(&FakeMoveBaseServer::executeCb, this, _1), false)
  {
    as_.registerPreemptCallback(boost::bind(&FakeMoveBaseServer::preemptCb, this));
    as_.start();
  }

  ~FakeMoveBaseServer()
  {
    // Release a goal that is still being executed so the SimpleActionServer's
    // internal thread can join before this object is torn down.
    {
      std::lock_guard<std::mutex> lock(mtx_);
      command_ = Abort;
    }
    cv_.notify_all();
  }

  // The execute callback blocks until a terminal outcome is commanded, like a
  // real move_base that keeps a goal active while navigating. Returning without
  // a terminal status would make actionlib abort the goal automatically.
  void executeCb(const move_base_msgs::MoveBaseGoalConstPtr& goal)
  {
    {
      std::lock_guard<std::mutex> lock(mtx_);
      last_goal_ = *goal;
      goal_received_count_++;
      command_ = None;
      preempted_ = false;
      if (auto_succeed_)
      {
        move_base_msgs::MoveBaseResult result;
        as_.setSucceeded(result);
        return;
      }
    }

    std::unique_lock<std::mutex> lock(mtx_);
    cv_.wait(lock, [this]() { return command_ != None || preempted_; });
    const Command outcome = command_;
    command_ = None;
    if (outcome == None && preempted_)
    {
      preempted_ = false;
      move_base_msgs::MoveBaseResult result;
      as_.setPreempted(result);
    }
    else if (outcome == Abort)
    {
      move_base_msgs::MoveBaseResult result;
      as_.setAborted(result);
    }
    else if (outcome == Succeed)
    {
      move_base_msgs::MoveBaseResult result;
      as_.setSucceeded(result);
    }
  }

  void preemptCb()
  {
    std::lock_guard<std::mutex> lock(mtx_);
    preempted_ = true;
    cv_.notify_all();
  }

  void setAutoSucceed(bool auto_succeed)
  {
    std::lock_guard<std::mutex> lock(mtx_);
    auto_succeed_ = auto_succeed;
  }

  void succeedActive()
  {
    {
      std::lock_guard<std::mutex> lock(mtx_);
      command_ = Succeed;
    }
    cv_.notify_all();
  }

  void abortActive()
  {
    {
      std::lock_guard<std::mutex> lock(mtx_);
      command_ = Abort;
    }
    cv_.notify_all();
  }

  bool isActive()
  {
    std::lock_guard<std::mutex> lock(mtx_);
    return as_.isActive();
  }

  int getGoalReceivedCount()
  {
    std::lock_guard<std::mutex> lock(mtx_);
    return goal_received_count_;
  }

private:
  enum Command { None, Succeed, Abort };

  actionlib::SimpleActionServer<move_base_msgs::MoveBaseAction> as_;
  move_base_msgs::MoveBaseGoal last_goal_;
  bool auto_succeed_{false};
  int goal_received_count_{0};
  Command command_{None};
  bool preempted_{false};
  std::mutex mtx_;
  std::condition_variable cv_;
};

class MoveBaseExecutionControllerTest : public ::testing::Test {
protected:
  void SetUp() override
  {
    nh_ = std::make_unique<ros::NodeHandle>();
    server_ = std::make_unique<FakeMoveBaseServer>(*nh_, "move_base_test");
    controller_ = std::make_unique<MoveBaseExecutionController>(*nh_, "move_base_test");
  }

  void TearDown() override
  {
    controller_.reset();
    server_.reset();
    nh_.reset();
  }

  std::unique_ptr<ros::NodeHandle> nh_;
  std::unique_ptr<FakeMoveBaseServer> server_;
  std::unique_ptr<MoveBaseExecutionController> controller_;
};

TEST_F(MoveBaseExecutionControllerTest, InitialState)
{
  EXPECT_EQ(controller_->getPhase(), "Idle");
  EXPECT_EQ(controller_->getGoalRevision(), 0u);
  EXPECT_EQ(controller_->getCancelGeneration(), 0u);
  EXPECT_FALSE(controller_->isGoalReached());
  EXPECT_FALSE(controller_->isGoalAborted());
}

TEST_F(MoveBaseExecutionControllerTest, SendGoalAndSucceed)
{
  server_->setAutoSucceed(true);
  move_base_msgs::MoveBaseGoal goal;
  goal.target_pose.header.frame_id = "map";
  goal.target_pose.pose.position.x = 1.0;
  goal.target_pose.pose.position.y = 2.0;

  bool sent = controller_->sendGoal(goal, "test_task");
  EXPECT_TRUE(sent);
  EXPECT_EQ(controller_->getGoalRevision(), 1u);
  EXPECT_FALSE(controller_->getExecutionId().empty());

  // Spin to process action callbacks
  ros::Time start = ros::Time::now();
  while (ros::ok() && controller_->getPhase() != "Succeeded" && (ros::Time::now() - start).toSec() < 2.0)
  {
    ros::spinOnce();
    ros::Duration(0.01).sleep();
  }

  EXPECT_EQ(controller_->getPhase(), "Succeeded");
  EXPECT_TRUE(controller_->isGoalReached());
}

TEST_F(MoveBaseExecutionControllerTest, GoalEquivalence)
{
  move_base_msgs::MoveBaseGoal g1;
  g1.target_pose.header.frame_id = "map";
  g1.target_pose.pose.position.x = 1.000;
  g1.target_pose.pose.position.y = 2.000;
  g1.target_pose.pose.orientation.w = 1.0;

  move_base_msgs::MoveBaseGoal g2;
  g2.target_pose.header.frame_id = "map";
  g2.target_pose.pose.position.x = 1.010;
  g2.target_pose.pose.position.y = 2.010;
  g2.target_pose.pose.orientation.w = 1.0;

  move_base_msgs::MoveBaseGoal g3;
  g3.target_pose.header.frame_id = "map";
  g3.target_pose.pose.position.x = 2.000;
  g3.target_pose.pose.position.y = 2.000;
  g3.target_pose.pose.orientation.w = 1.0;

  controller_->setTolerances(0.05, 0.05);

  EXPECT_TRUE(controller_->isSameGoal(g1, g2));
  EXPECT_FALSE(controller_->isSameGoal(g1, g3));
}

TEST_F(MoveBaseExecutionControllerTest, CancelActiveGoal)
{
  server_->setAutoSucceed(false);
  move_base_msgs::MoveBaseGoal goal;
  goal.target_pose.header.frame_id = "map";
  goal.target_pose.pose.position.x = 5.0;

  controller_->sendGoal(goal, "test_task");

  ros::Time start = ros::Time::now();
  while (ros::ok() && !server_->isActive() && (ros::Time::now() - start).toSec() < 2.0)
  {
    ros::spinOnce();
    ros::Duration(0.01).sleep();
  }

  controller_->cancelActive();
  EXPECT_EQ(controller_->getCancelGeneration(), 1u);

  start = ros::Time::now();
  while (ros::ok() && controller_->getPhase() != "Cancelled" && (ros::Time::now() - start).toSec() < 2.0)
  {
    ros::spinOnce();
    ros::Duration(0.01).sleep();
  }

  EXPECT_EQ(controller_->getPhase(), "Cancelled");
  EXPECT_TRUE(controller_->isGoalCancelled());
}

TEST_F(MoveBaseExecutionControllerTest, ResetController)
{
  move_base_msgs::MoveBaseGoal goal;
  goal.target_pose.header.frame_id = "map";
  goal.target_pose.pose.position.x = 10.0;

  controller_->sendGoal(goal, "test_task");
  controller_->reset();

  EXPECT_EQ(controller_->getPhase(), "Idle");
  EXPECT_TRUE(controller_->getExecutionId().empty());
}

TEST_F(MoveBaseExecutionControllerTest, CapabilityService)
{
  // The blocking service call needs the node to process callbacks; this test
  // does not drive goals/cancels, so a scoped spinner is safe here.
  ros::AsyncSpinner spinner(1);
  spinner.start();

  ros::ServiceClient client = nh_->serviceClient<wolf_msgs::GetNavigationCapabilities>("get_navigation_capabilities");
  bool exists = client.waitForExistence(ros::Duration(1.0));
  EXPECT_TRUE(exists);

  wolf_msgs::GetNavigationCapabilities srv;
  srv.request.client_protocol_version = 1;
  bool called = client.call(srv);
  EXPECT_TRUE(called);
  EXPECT_TRUE(srv.response.success);
  EXPECT_EQ(srv.response.supported_mode, "ReplaceActiveGoal");
  EXPECT_EQ(srv.response.protocol_version, 1u);

  spinner.stop();
}

// REV-005: repeated default cancels while already stopping must not duplicate
// the cancel generation or reissue cancelGoal().
TEST_F(MoveBaseExecutionControllerTest, CancelActiveIsIdempotentWhileStopping)
{
  server_->setAutoSucceed(false);
  move_base_msgs::MoveBaseGoal goal;
  goal.target_pose.header.frame_id = "map";
  goal.target_pose.pose.position.x = 5.0;

  controller_->sendGoal(goal, "test_task");

  ros::Time start = ros::Time::now();
  while (ros::ok() && !server_->isActive() && (ros::Time::now() - start).toSec() < 2.0)
  {
    ros::spinOnce();
    ros::Duration(0.01).sleep();
  }

  controller_->cancelActive();
  EXPECT_EQ(controller_->getPhase(), "Stopping");
  EXPECT_EQ(controller_->getCancelGeneration(), 1u);

  // A second default cancel while already stopping for the same generation is
  // a duplicate: it must neither advance the generation nor reissue the cancel.
  controller_->cancelActive();
  EXPECT_EQ(controller_->getCancelGeneration(), 1u);
  EXPECT_EQ(controller_->getPhase(), "Stopping");
}

// REV-005: a stale caller-supplied cancel generation must never overwrite the
// current one.
TEST_F(MoveBaseExecutionControllerTest, StaleCancelGenerationIsIgnored)
{
  server_->setAutoSucceed(false);
  move_base_msgs::MoveBaseGoal goal;
  goal.target_pose.header.frame_id = "map";
  goal.target_pose.pose.position.x = 5.0;

  controller_->sendGoal(goal, "test_task");

  ros::Time start = ros::Time::now();
  while (ros::ok() && !server_->isActive() && (ros::Time::now() - start).toSec() < 2.0)
  {
    ros::spinOnce();
    ros::Duration(0.01).sleep();
  }

  controller_->cancelActive();
  EXPECT_EQ(controller_->getCancelGeneration(), 1u);

  // An explicit re-cancel with a newer generation re-issues the stop.
  controller_->cancelActive(2);
  EXPECT_EQ(controller_->getCancelGeneration(), 2u);

  // A caller-supplied generation older than the current one is stale.
  controller_->cancelActive(1);
  EXPECT_EQ(controller_->getCancelGeneration(), 2u);
}

// REV-005: a stop that targets a goal revision which is no longer current must
// never cancel the goal that replaced it.
TEST_F(MoveBaseExecutionControllerTest, CancelTargetedAtStaleRevisionIsIgnored)
{
  move_base_msgs::MoveBaseGoal first;
  first.target_pose.header.frame_id = "map";
  first.target_pose.pose.position.x = 1.0;

  move_base_msgs::MoveBaseGoal second;
  second.target_pose.header.frame_id = "map";
  second.target_pose.pose.position.x = 9.0;

  controller_->sendGoal(first, "task_a");
  controller_->sendGoal(second, "task_b");  // revision 2 is current

  // A delayed stop for revision 1 must be a no-op.
  controller_->cancelActive(0, 1);
  EXPECT_EQ(controller_->getGoalRevision(), 2u);
  EXPECT_EQ(controller_->getCancelGeneration(), 0u);
  EXPECT_NE(controller_->getPhase(), "Stopping");

  // A stop targeted at the current revision still works.
  controller_->cancelActive(0, 2);
  EXPECT_EQ(controller_->getPhase(), "Stopping");
  EXPECT_EQ(controller_->getCancelGeneration(), 1u);
}

// REV-005: a stop request must not fabricate a Cancelled outcome when the goal
// actually succeeded; the backend result is the authoritative terminal state.
TEST_F(MoveBaseExecutionControllerTest, StopRequestDoesNotMaskNaturalSuccess)
{
  server_->setAutoSucceed(false);
  move_base_msgs::MoveBaseGoal goal;
  goal.target_pose.header.frame_id = "map";
  goal.target_pose.pose.position.x = 5.0;

  controller_->sendGoal(goal, "test_task");

  ros::Time start = ros::Time::now();
  while (ros::ok() && !server_->isActive() && (ros::Time::now() - start).toSec() < 2.0)
  {
    ros::spinOnce();
    ros::Duration(0.01).sleep();
  }

  controller_->cancelActive();
  EXPECT_EQ(controller_->getPhase(), "Stopping");

  // Succeed the goal before the cancel reaches the action server so the
  // backend result is SUCCEEDED even though a stop was requested.
  server_->succeedActive();
  start = ros::Time::now();
  while (ros::ok() && controller_->getPhase() == "Stopping" && (ros::Time::now() - start).toSec() < 2.0)
  {
    ros::spinOnce();
    ros::Duration(0.01).sleep();
  }

  EXPECT_EQ(controller_->getPhase(), "Succeeded");
  EXPECT_TRUE(controller_->isGoalReached());
  EXPECT_FALSE(controller_->isGoalCancelled());
}

// REV-005: reset() must invalidate in-flight callbacks so a late doneCb from
// the previous goal cannot overwrite the Idle phase.
TEST_F(MoveBaseExecutionControllerTest, ResetInvalidatesInFlightCallbacks)
{
  server_->setAutoSucceed(false);
  move_base_msgs::MoveBaseGoal goal;
  goal.target_pose.header.frame_id = "map";
  goal.target_pose.pose.position.x = 10.0;

  controller_->sendGoal(goal, "test_task");

  ros::Time start = ros::Time::now();
  while (ros::ok() && !server_->isActive() && (ros::Time::now() - start).toSec() < 2.0)
  {
    ros::spinOnce();
    ros::Duration(0.01).sleep();
  }

  const uint64_t revision_before_reset = controller_->getGoalRevision();
  controller_->reset();
  EXPECT_EQ(controller_->getPhase(), "Idle");
  EXPECT_GT(controller_->getGoalRevision(), revision_before_reset);

  // The previous goal succeeds after the reset: its callback is stale and must
  // not regress the controller out of Idle.
  server_->succeedActive();
  start = ros::Time::now();
  while (ros::ok() && (ros::Time::now() - start).toSec() < 2.0)
  {
    ros::spinOnce();
    ros::Duration(0.01).sleep();
  }

  EXPECT_EQ(controller_->getPhase(), "Idle");
  EXPECT_FALSE(controller_->isGoalReached());
}

// REV-004: a terminal flag set for an older goal revision must not be consumed
// as if it belonged to the current revision.
TEST_F(MoveBaseExecutionControllerTest, TerminalFlagsAreRevisionVersioned)
{
  server_->setAutoSucceed(false);
  move_base_msgs::MoveBaseGoal first;
  first.target_pose.header.frame_id = "map";
  first.target_pose.pose.position.x = 1.0;

  controller_->sendGoal(first, "task_a");

  ros::Time start = ros::Time::now();
  while (ros::ok() && !server_->isActive() && (ros::Time::now() - start).toSec() < 2.0)
  {
    ros::spinOnce();
    ros::Duration(0.01).sleep();
  }

  // First goal succeeds (revision 1).
  server_->succeedActive();
  start = ros::Time::now();
  while (ros::ok() && !controller_->isGoalReached() && (ros::Time::now() - start).toSec() < 2.0)
  {
    ros::spinOnce();
    ros::Duration(0.01).sleep();
  }
  ASSERT_TRUE(controller_->isGoalReached());

  // A replacement goal is admitted: its revision advances and the success of
  // the previous revision must no longer be reported.
  move_base_msgs::MoveBaseGoal second;
  second.target_pose.header.frame_id = "map";
  second.target_pose.pose.position.x = 9.0;
  controller_->sendGoal(second, "task_b");

  EXPECT_EQ(controller_->getGoalRevision(), 2u);
  EXPECT_FALSE(controller_->isGoalReached());
  EXPECT_FALSE(controller_->isGoalCancelled());
  EXPECT_FALSE(controller_->isGoalAborted());
}

} // namespace test
} // namespace wolf_navigation_utils

int main(int argc, char** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  ros::init(argc, argv, "test_move_base_execution_controller");
  return RUN_ALL_TESTS();
}
