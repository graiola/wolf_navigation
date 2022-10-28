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
#include "wolf_navigation/move_base_planner.h"

int main(int argc, char** argv)
{
  std::string ns = "move_base_planner";

  ros::init(argc, argv, ns);

  ros::NodeHandle n(ns); // load the relative namespace



  return 0;
}
