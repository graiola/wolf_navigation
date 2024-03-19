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
 * original code and license notice here: http://wiki.ros.org/explore_lite
 */

#ifndef WOLF_NAVIGATION_UTILS_COSTMAP_TOOLS_H
#define WOLF_NAVIGATION_UTILS_COSTMAP_TOOLS_H

#include <stack>
#include <costmap_2d/costmap_2d.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PolygonStamped.h>
#include <ros/ros.h>

namespace wolf_navigation_utils
{
  /**
   * @brief Determine 4-connected neighbourhood of an input cell, checking for map
   * edges
   * @param idx input cell index
   * @param costmap Reference to map data
   * @return neighbour cell indexes
   */
  std::vector<unsigned int> nhood4(unsigned int idx,
                                   const costmap_2d::Costmap2D &costmap)
  {
    // get 4-connected neighbourhood indexes, check for edge of map
    std::vector<unsigned int> out;

    unsigned int size_x_ = costmap.getSizeInCellsX(),
                 size_y_ = costmap.getSizeInCellsY();

    if (idx > size_x_ * size_y_ - 1)
    {
      ROS_WARN("Evaluating nhood for offmap point");
      return out;
    }

    if (idx % size_x_ > 0)
    {
      out.push_back(idx - 1);
    }
    if (idx % size_x_ < size_x_ - 1)
    {
      out.push_back(idx + 1);
    }
    if (idx >= size_x_)
    {
      out.push_back(idx - size_x_);
    }
    if (idx < size_x_ * (size_y_ - 1))
    {
      out.push_back(idx + size_x_);
    }
    return out;
  }

  /**
   * @brief Determine 8-connected neighbourhood of an input cell, checking for map
   * edges
   * @param idx input cell index
   * @param costmap Reference to map data
   * @return neighbour cell indexes
   */
  std::vector<unsigned int> nhood8(unsigned int idx,
                                   const costmap_2d::Costmap2D &costmap)
  {
    // get 8-connected neighbourhood indexes, check for edge of map
    std::vector<unsigned int> out = nhood4(idx, costmap);

    unsigned int size_x_ = costmap.getSizeInCellsX(),
                 size_y_ = costmap.getSizeInCellsY();

    if (idx > size_x_ * size_y_ - 1)
    {
      return out;
    }

    if (idx % size_x_ > 0 && idx >= size_x_)
    {
      out.push_back(idx - 1 - size_x_);
    }
    if (idx % size_x_ > 0 && idx < size_x_ * (size_y_ - 1))
    {
      out.push_back(idx - 1 + size_x_);
    }
    if (idx % size_x_ < size_x_ - 1 && idx >= size_x_)
    {
      out.push_back(idx + 1 - size_x_);
    }
    if (idx % size_x_ < size_x_ - 1 && idx < size_x_ * (size_y_ - 1))
    {
      out.push_back(idx + 1 + size_x_);
    }

    return out;
  }

  /**
   * @brief Find nearest cell of a specified value using bfs or dfs
   * @param result Index of located cell
   * @param start Index initial cell to search from
   * @param val Specified value to search for
   * @param costmap Reference to map data
   * @return True if a cell with the requested value was found
   */
  bool nearestCell(unsigned int &result, unsigned int start, unsigned char val,
                   const costmap_2d::Costmap2D &costmap, bool use_bfs)
  {
    const unsigned char *map = costmap.getCharMap();
    const unsigned int size_x = costmap.getSizeInCellsX(),
                       size_y = costmap.getSizeInCellsY();

    if (start >= size_x * size_y)
    {
      return false;
    }

    // initialize depth-first search
    std::queue<unsigned int> bfs;
    std::stack<unsigned int> dfs;

    std::vector<bool> visited_flag(size_x * size_y, false);

    // push initial cell
    (use_bfs) ? bfs.push(start) : dfs.push(start);

    visited_flag[start] = true;

    // search for neighbouring cell matching value
    while (!((use_bfs) ? bfs.empty() : dfs.empty()))
    {
      unsigned int idx = (use_bfs) ? bfs.front() : dfs.top();
      (use_bfs) ? bfs.pop() : dfs.pop();

      // return if cell of correct value is found
      if (map[idx] == val)
      {
        result = idx;
        return true;
      }

      // iterate over all adjacent unvisited cells
      for (unsigned nbr : nhood8(idx, costmap))
      {
        if (!visited_flag[nbr])
        {
          (use_bfs) ? bfs.push(nbr) : dfs.push(nbr);
          visited_flag[nbr] = true;
        }
      }
    }

    return false;
  }
}
#endif
