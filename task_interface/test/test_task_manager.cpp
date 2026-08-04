#include <gtest/gtest.h>
#include <ros/ros.h>
#include <condition_variable>
#include <mutex>
#include <actionlib/server/simple_action_server.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <task_interface/task_manager.h>

namespace task_interface {
namespace test {

// A TaskGoto-like task: finishes when the admitted goal is reached and resets
// to IDLE when it is aborted.
class TestGotoTask : public Task
{
public:
  TestGotoTask(const move_base_msgs::MoveBaseGoal& goal)
    : goal_(goal)
  {
  }

  void onIdle() override {}
  void onPaused() override {}
  void onRunning() override
  {
    if (task_manager_->isGoalReached())
      setTrigger(Task::FINISHED);
    else if (task_manager_->isGoalAborted())
      setTrigger(Task::IDLE);
  }
  void onFinished() override {}
  void entryIdle() override {}
  void entryPaused() override {}
  void entryRunning() override {}
  void entryFinished() override {}

private:
  move_base_msgs::MoveBaseGoal goal_;
};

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

class TaskManagerTest : public ::testing::Test {
protected:
  void SetUp() override
  {
    nh_ = std::make_unique<ros::NodeHandle>();
    server_ = std::make_unique<FakeMoveBaseServer>(*nh_, "move_base");
    manager_ = std::make_unique<TaskManager>(*nh_, 10.0);
  }

  void TearDown() override
  {
    manager_.reset();
    server_.reset();
    nh_.reset();
  }

  static move_base_msgs::MoveBaseGoal goal_at(double x)
  {
    move_base_msgs::MoveBaseGoal goal;
    goal.target_pose.header.frame_id = "map";
    goal.target_pose.pose.position.x = x;
    goal.target_pose.pose.position.y = 0.0;
    return goal;
  }

  void spin()
  {
    ros::spinOnce();
    ros::Duration(0.01).sleep();
  }

  void spin_for(double seconds)
  {
    const ros::Time deadline = ros::Time::now() + ros::Duration(seconds);
    while (ros::ok() && ros::Time::now() < deadline)
      spin();
  }

  template <typename Predicate>
  bool wait_until(Predicate predicate, double timeout_sec = 2.0)
  {
    const ros::Time deadline = ros::Time::now() + ros::Duration(timeout_sec);
    while (ros::ok() && ros::Time::now() < deadline)
    {
      if (predicate())
        return true;
      spin();
    }
    return predicate();
  }

  std::unique_ptr<ros::NodeHandle> nh_;
  std::unique_ptr<FakeMoveBaseServer> server_;
  std::unique_ptr<TaskManager> manager_;
};

// F3/REV-013: goal-equivalence tolerances must be loaded from the private
// namespace's goal_xy_tolerance/goal_yaw_tolerance parameters at construction
// (setTolerances() was previously wired only in tests, never in production).
TEST(TaskManagerToleranceConfig, LoadsConfiguredTolerancesFromParameterServer)
{
  ros::NodeHandle nh("tolerance_config_test");
  nh.setParam("goal_xy_tolerance", 0.42);
  nh.setParam("goal_yaw_tolerance", 0.17);

  TaskManager manager(nh, 10.0);
  EXPECT_DOUBLE_EQ(manager.getController()->getXyTolerance(), 0.42);
  EXPECT_DOUBLE_EQ(manager.getController()->getYawTolerance(), 0.17);

  nh.deleteParam("goal_xy_tolerance");
  nh.deleteParam("goal_yaw_tolerance");
}

TEST(TaskManagerToleranceConfig, DefaultsToUnconfiguredValuesWhenParametersAbsent)
{
  ros::NodeHandle nh("tolerance_config_default_test");
  TaskManager manager(nh, 10.0);
  EXPECT_DOUBLE_EQ(manager.getController()->getXyTolerance(), 0.05);
  EXPECT_DOUBLE_EQ(manager.getController()->getYawTolerance(), 0.05);
}

// REV-004 ordering regression: the manager must admit a replacement task's goal
// to the controller before that task's terminal evaluation runs, so a success
// delivered for the previous goal can never finish the replacement task.
TEST_F(TaskManagerTest, ReplacementTaskNotFinishedByPreviousGoalSuccess)
{
  server_->setAutoSucceed(false);

  const auto task_a = Task::Ptr(new TestGotoTask(goal_at(1.0)));
  const auto task_b = Task::Ptr(new TestGotoTask(goal_at(9.0)));
  ASSERT_TRUE(manager_->registerTask(task_a, 1, "task_a"));
  ASSERT_TRUE(manager_->registerTask(task_b, 2, "task_b"));

  // Task A starts and its goal is admitted (revision 1).
  task_a->start();
  manager_->step(0.1);
  spin();
  manager_->step(0.1);
  spin();
  ASSERT_TRUE(wait_until([this]() { return server_->isActive(); }));
  ASSERT_EQ(manager_->getController()->getGoalRevision(), 1u);
  ASSERT_EQ(task_a->getState(), Task::RUNNING);

  // A's goal succeeds while A is still running and before B preempts it. The
  // terminal flag is stamped for revision 1, which is still the current one.
  server_->succeedActive();
  spin();
  EXPECT_TRUE(manager_->getController()->isGoalReached());

  // B (higher priority) starts and preempts A. On the next step the manager
  // admits B's goal (revision 2) BEFORE B's terminal evaluation, so A's stale
  // success cannot mark B finished.
  task_b->start();
  manager_->step(0.1);
  spin();
  manager_->step(0.1);
  spin();

  EXPECT_EQ(manager_->getController()->getGoalRevision(), 2u);
  EXPECT_EQ(task_b->getState(), Task::RUNNING);
  EXPECT_EQ(task_a->getState(), Task::PAUSED);
  EXPECT_TRUE(wait_until([this]() { return server_->getGoalReceivedCount() == 2; }));
}

// REV-005 regression: stopping a running task must not report FINISHED before
// the backend terminal acknowledgement arrives.
TEST_F(TaskManagerTest, StopWaitsForBackendTerminalAck)
{
  server_->setAutoSucceed(false);

  const auto task_a = Task::Ptr(new TestGotoTask(goal_at(1.0)));
  ASSERT_TRUE(manager_->registerTask(task_a, 1, "task_a"));

  task_a->start();
  manager_->step(0.1);
  spin();
  manager_->step(0.1);
  spin();
  ASSERT_TRUE(wait_until([this]() { return server_->isActive(); }));
  ASSERT_EQ(task_a->getState(), Task::RUNNING);

  // Stop the running task: it must transition to STOPPING and stay there until
  // the controller acknowledges a terminal outcome for the admitted revision.
  task_a->stop();
  EXPECT_EQ(task_a->getState(), Task::STOPPING);
  manager_->step(0.1);
  spin();
  EXPECT_EQ(task_a->getState(), Task::STOPPING);

  // The backend cancel acknowledgement (PREEMPTED -> Cancelled) for revision 1.
  ASSERT_TRUE(wait_until([this]() { return manager_->getController()->isGoalCancelled(); }));

  // The task is allowed to finish only after the backend acknowledgement.
  manager_->step(0.1);
  spin();
  EXPECT_EQ(task_a->getState(), Task::FINISHED);
}

} // namespace test
} // namespace task_interface

int main(int argc, char** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  ros::init(argc, argv, "test_task_manager");
  return RUN_ALL_TESTS();
}
