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

#include "wolf_navigation/task_manager.h"

using namespace wolf_navigation;

int main(int argc, char** argv)
{
  std::string ns = "task_manager_node";

  ros::init(argc, argv, ns);

  ros::NodeHandle n(ns); // load the relative namespace

  double frequency = 10.0; // Hz
  n.getParam("frequency",frequency);

  std::vector<std::string> plugins;
  n.getParam("plugins",plugins);

  std::vector<std::string> names;
  n.getParam("names",names);

  std::vector<int> priorities;
  n.getParam("priorities",priorities);

  // Checks
  if(plugins.size()!=names.size() && plugins.size()!=priorities.size())
  {
    ROS_ERROR("Lists have a different size, please check plugins.xml");
    return 1;
  }
  if(plugins.empty())
  {
    ROS_ERROR("Plugins list is empty, please check plugins.xml");
    return 1;
  }

  std::vector<TaskManager::TaskInfo> tasks;
  for(unsigned int i=0; i<plugins.size(); i++)
  {
    tasks.push_back(TaskManager::TaskInfo(plugins[i],names[i],static_cast<unsigned int>(priorities[i])));
    ROS_INFO("Loading plugin %s with name %s and priority %i",plugins[i].c_str(),names[i].c_str(),priorities[i]);
  }

  TaskManager task_manager(tasks,frequency);

  task_manager.loop();

  return 0;
}
