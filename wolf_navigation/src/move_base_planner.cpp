#include "wolf_navigation/move_base_planner.h"
#include "wolf_navigation/tasks/waypoints/task_waypoints.h"
#include "wolf_navigation/tasks/homing/task_homing.h"

#define TOL 0.01

bool compare_priorities (const wolf_navigation::Task* first, const wolf_navigation::Task* second)
{
  return ( first->getPriority() >= second->getPriority() );
}

inline static double dist(const geometry_msgs::Point& one,
                          const geometry_msgs::Point& two)
{
  double dx = one.x - two.x;
  double dy = one.y - two.y;
  double dist = sqrt(dx * dx + dy * dy);
  return dist;
}

inline static double dist(const move_base_msgs::MoveBaseGoal& one,
                          const move_base_msgs::MoveBaseGoal& two)
{
  return dist(one.target_pose.pose.position,two.target_pose.pose.position);
}

inline static bool operator==(const geometry_msgs::Point& one,
                              const geometry_msgs::Point& two)
{
  double dx = one.x - two.x;
  double dy = one.y - two.y;
  double dist = sqrt(dx * dx + dy * dy);
  return dist < TOL;
}

inline static bool operator==(const move_base_msgs::MoveBaseGoal& one,
                              const move_base_msgs::MoveBaseGoal& two)
{
  return (one.target_pose.pose.position == two.target_pose.pose.position);
}

namespace wolf_navigation
{

MoveBasePlanner::MoveBasePlanner()
  :timer_(0.0)
  ,goal_reached_(false)
  ,goal_aborted_(false)
{

  #ifdef RT_GUI
  rt_gui::RtGuiClient::getIstance().init("wolf_panel","move_base_planner");
  #endif

  // Create the tasks (FIXME plugin and or factory)
  Task::Ptr task_waypoints = std::make_shared<TaskWaypoints>(0,this,"waypoints");
  tasks_.push_back(task_waypoints);

  Task::Ptr task_homing = std::make_shared<TaskHoming>(10,this,"homing");
  tasks_.push_back(task_homing);

  //Task::Ptr task_waypoints1 = std::make_shared<TaskWaypoints>(1,this,"waypoints1");
  //tasks_.push_back(task_waypoints1);
  //
  //Task::Ptr task_waypoints3 = std::make_shared<TaskWaypoints>(3,this,"waypoints3");
  //tasks_.push_back(task_waypoints3);

 move_base_.reset(new MoveBaseClient("move_base", true));
}

MoveBasePlanner::~MoveBasePlanner()
{

}

void MoveBasePlanner::loop()
{

  double freq = 10; // FIXME Export
  double dt = 1.0/freq;
  ros::Rate rate(freq);

  while(ros::ok())
  {

    // check if there is a running task, otherwise clean the running_task_
    bool is_any_running = false;
    if(running_task_.get()!=nullptr)
    {
      for(unsigned int i=0; i<tasks_.size(); i++)
      {
        if(tasks_[i]->getState() == Task::RUNNING)
          is_any_running = true;
      }
      if(!is_any_running)
      {
        running_task_.set(nullptr);
        reset();
      }
    }

    // update all tasks
    for(unsigned int i=0; i<tasks_.size(); i++)
      tasks_[i]->update(dt);

    move_base_msgs::MoveBaseGoal goal = move_base_msgs::MoveBaseGoal();
    double pause_time = 0.0;
    bool same_goal = false;

    if(running_task_.get()!=nullptr)
    {
      goal = running_task_.get()->getGoal();
      pause_time = running_task_.get()->getPauseTime();

      // auto robot_pose = costmap_client_.getRobotPose();

      // check if we are pursuing the same goal
      same_goal = prev_goal_ == goal;

      if(!same_goal && timer_ <= 0.0)
      {
        move_base_->sendGoal(goal);
        timer_ = pause_time;
        prev_goal_ = goal;
      }
      else if(move_base_->getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
      {
        timer_= timer_ - dt;
      }

      // Update the triggers
      goal_reached_ = goal_reached_trigger_.update(move_base_->getState() == actionlib::SimpleClientGoalState::SUCCEEDED);
      goal_aborted_ = goal_aborted_trigger_.update(move_base_->getState() == actionlib::SimpleClientGoalState::ABORTED);
    }

#ifdef RT_GUI
    rt_gui::RtGuiClient::getIstance().sync();
#endif

    ros::spinOnce();

    rate.sleep();
  }

}

void MoveBasePlanner::requestToRun(Task* task)
{
  if(running_task_.get()!=nullptr)
  {
    if(compare_priorities(task,running_task_.get()))
    {
      // running task becomes paused
      running_task_.get()->changeState(Task::PAUSED);
      // new task becomes running
      task->changeState(Task::RUNNING);
      running_task_.set(task);
      // clean current goals and timers
      reset();
    }
  }
  else // no running task
  {
    running_task_.set(task);
    running_task_.get()->changeState(Task::RUNNING);
  }
}

void MoveBasePlanner::reset()
{
  move_base_->cancelAllGoals();
  timer_ = 0.0;
  prev_goal_ = move_base_msgs::MoveBaseGoal();
}

actionlib::SimpleClientGoalState MoveBasePlanner::getState()
{
  return move_base_->getState();
}

bool MoveBasePlanner::isGoalReached()
{
  return goal_reached_;
}

bool MoveBasePlanner::isGoalAborted()
{
  return goal_aborted_;
}


}  // namespace
