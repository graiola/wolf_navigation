/*
 * Copyright (C) 2022 Gennaro Raiola
 * Author: Gennaro Raiola, Federico Rollo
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
*/

/*
 * @brief follow_waypoints_node.cpp
 * A simple interface to send a sequence of waypoints to move_base
 */

#include <thread>
#include "wolf_waypoints/waypoints.h"

#ifdef RT_GUI
#include <rt_gui/rt_gui_client.h>
#endif

static bool _running = false;
static bool _patrol_mode = false;
static double _wait_duration = 360.0;
static std::shared_ptr<MoveBaseClient> _move_base;
static Waypoints::Ptr _waypoints;

#define NODE_NAME "waypoints_node"

void callback(const geometry_msgs::PoseStamped& waypoint)
{
  _waypoints->addWaypoint(waypoint);
}

void start()
{
  ROS_INFO_NAMED(NODE_NAME,"Start following waypoints");
  _running = true;
}

void stop()
{
  ROS_INFO_NAMED(NODE_NAME,"Stop following waypoints");
  _running = false;
  _waypoints->cancelAllGoals();
}

void reset()
{
  ROS_INFO_NAMED(NODE_NAME,"Reset all waypoints");
  _running = false;
  _waypoints->removeAllWaypoints();
}

void loop()
{

  while(ros::ok())
  {
    if(_running && _waypoints->getNumberOfWaypoints())
    {
      auto goal    = _waypoints->getCurrentWaypointGoal();
      auto id      = _waypoints->getCurrentWaypointId();
      auto time    = _waypoints->getCurrentWaypointPauseTime();

      if(id != -1)
      {
        ROS_INFO_NAMED(NODE_NAME,"The robot is moving toward waypoint %i",id);

        _move_base->sendGoal(goal);

        _move_base->waitForResult(ros::Duration(_wait_duration));
        auto state = _move_base->getState();

        if (state == actionlib::SimpleClientGoalState::SUCCEEDED)
        {
          if(_patrol_mode)
            _waypoints->moveToNextWaypoint();
          else
            _waypoints->removeWaypoint(id);
          ROS_INFO_NAMED(NODE_NAME,"The robot reached waypoint %i",id);

          ROS_INFO_NAMED(NODE_NAME,"The robot is waiting in waypoint %i for %f sec",id,time);
          ros::Duration(time).sleep();
        }
        else if(state == actionlib::SimpleClientGoalState::ABORTED)
        {
          ROS_WARN_NAMED(NODE_NAME,"The robot did not reach waypoint %i, aborted",id);
        }
        else
          ROS_WARN_NAMED(NODE_NAME,"The robot failed to reach waypoint %i",id);
      }
      else
        ROS_WARN_NAMED(NODE_NAME,"Invalid waypoint id %i",id);


      ros::Duration(0.25).sleep();
    }
  }
}

int main(int argc, char** argv)
{
  std::string ns = NODE_NAME;

  ros::init(argc, argv, ns);

  ros::NodeHandle n(ns); // load the relative namespace

  _move_base.reset(new MoveBaseClient("move_base", true));

  _waypoints.reset(new Waypoints(n,_move_base));

  ros::Subscriber sub = n.subscribe("waypoints", 1000, callback);

  // create interface
  #ifdef RT_GUI
  if(rt_gui::RtGuiClient::getIstance().init("wolf_panel","waypoints"))
  {
    rt_gui::RtGuiClient::getIstance().addTrigger(std::string("waypoints"),std::string("Start"),&start);
    rt_gui::RtGuiClient::getIstance().addTrigger(std::string("waypoints"),std::string("Stop"),&stop);
    rt_gui::RtGuiClient::getIstance().addBool(std::string("waypoints"),std::string("Patrol mode"),&_patrol_mode);
    rt_gui::RtGuiClient::getIstance().addTrigger(std::string("waypoints"),std::string("Reset"),&reset);
  }
  #endif

  std::thread navigation_loop(loop);

  ros::Rate rate(50.0);
  while(ros::ok())
  {
    #ifdef RT_GUI
    rt_gui::RtGuiClient::getIstance().sync();
    #endif
    rate.sleep();
  }

  navigation_loop.join();

  return 0;
}
