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

#ifndef TASK_EXPLORATION_H
#define TASK_EXPLORATION_H

#include <task_interface/task_interface.h>
#include <task_exploration/frontier_search.h>

#include <wolf_navigation_utils/costmap/costmap_client.h>

#include <std_msgs/ColorRGBA.h>
#include <visualization_msgs/MarkerArray.h>

#include <pluginlib/class_list_macros.h>

namespace task_exploration
{

  class TaskExploration : public task_interface::Task
  {

  public:
    typedef std::shared_ptr<TaskExploration> Ptr;

    TaskExploration() {}
    virtual ~TaskExploration() override;

    virtual void init(const ros::NodeHandle &nh, unsigned int priority, task_interface::TaskManager *task_manager, const std::string &task_name = "task_exploration") override;

  protected:
    virtual void onIdle() override;
    virtual void onPaused() override;
    virtual void onRunning() override;
    virtual void onFinished() override;

    virtual void entryIdle() override;
    virtual void entryPaused() override;
    virtual void entryRunning() override;
    virtual void entryFinished() override;

  private:
    bool goalOnBlacklist(const move_base_msgs::MoveBaseGoal &goal, const double &radius);

    bool goalOnBlacklist(const move_base_msgs::MoveBaseGoal &goal);

    bool goalOnBlacklist(const geometry_msgs::Point &point);

    void visualizeFrontiers(const std::vector<Frontier> &frontiers);

    void saveExploredMap(std::string mapname);

    void heatmapCallback(const nav_msgs::OccupancyGrid::ConstPtr &msg);

    std::shared_ptr<tf::TransformListener> tf_listener_;

    ros::Publisher marker_array_publisher_;

    FrontierSearch search_;

    size_t last_markers_count_;

    std_msgs::ColorRGBA blue_;
    std_msgs::ColorRGBA red_;
    std_msgs::ColorRGBA green_;

    std::vector<move_base_msgs::MoveBaseGoal> goals_blacklist_;

    double prev_distance_;
    ros::Time last_progress_;
    ros::Duration progress_timeout_;
    std::string map_name_;
    std::string save_path_;

    wolf_navigation_utils::Costmap2DClient::Ptr costmap_client_;

    // parameters
    bool use_bfs_;
    double potential_scale_;
    double orientation_scale_;
    double gain_scale_;
    bool visualize_;

    ros::Subscriber heatmap_sub_;
    std::vector<float> object_likelihood_map_;
    bool heatmap_received_;
    double gamma_;
  };

} // namespace

PLUGINLIB_EXPORT_CLASS(task_exploration::TaskExploration, task_interface::Task)

#endif
