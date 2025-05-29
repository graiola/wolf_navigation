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

 #ifndef TASK_EXPLORATION_FRONTIER_SEARCH_H
 #define TASK_EXPLORATION_FRONTIER_SEARCH_H
 
 #include <costmap_2d/costmap_2d.h>
 #include <geometry_msgs/Point.h>
 
 namespace task_exploration
 {
   /**
    * @brief Represents a frontier region in the map
    */
   struct Frontier
   {
     std::uint32_t size;                    ///< Number of cells in the frontier
     double min_distance;                  ///< Distance from robot to frontier
     double cost;                          ///< Heuristic cost (info gain vs distance)
     geometry_msgs::Point initial;        ///< First point that was found
     geometry_msgs::Point centroid;       ///< Average of all frontier points
     geometry_msgs::Point middle;         ///< Closest point to the robot
     std::vector<geometry_msgs::Point> points; ///< All points in the frontier
   };
 
   /**
    * @brief Thread-safe frontier-based exploration combined with object search
    */
   class FrontierSearch
   {
   public:
     /**
      * @brief Default constructor
      */
     FrontierSearch() {}
 
     /**
      * @brief Constructor for search task
      * @param costmap Pointer to costmap to search
      * @param potential_scale Weight for distance to frontier
      * @param gain_scale Weight for size (info gain)
      * @param min_frontier_size Frontiers smaller than this are ignored
      * @param use_bfs Whether to use BFS (true) or DFS (false)
      */
     FrontierSearch(costmap_2d::Costmap2D *costmap, double potential_scale,
                    double gain_scale, double min_frontier_size, bool use_bfs = false);
 
     /**
      * @brief Runs frontier search from a start position
      * @param position Robot's position in the world
      * @return List of discovered frontiers
      */
     std::vector<Frontier> searchFrom(geometry_msgs::Point position);
 
     /**
      * @brief Set a map indicating the likelihood of object presence
      * @param map A flattened grid of object likelihood scores
      */
     void setObjectLikelihoodMap(const std::vector<float> &map);
 
     /**
      * @brief Set the gamma factor to weight object likelihood in cost calculation
      * @param gamma The multiplier for object-likelihood influence
      */
     void setGamma(const double &gamma);
 
   protected:
     /**
      * @brief Constructs a frontier starting from a seed cell
      * @param initial_cell Index of the initial cell
      * @param reference Index of the robot position
      * @param frontier_flag Flags to mark already-included frontier cells
      * @return Fully built frontier
      */
     Frontier buildNewFrontier(unsigned int initial_cell, unsigned int reference,
                               std::vector<bool> &frontier_flag);
 
     /**
      * @brief Checks if a given cell qualifies as a new frontier point
      * @param idx Index to check
      * @param frontier_flag Frontier cell flags
      * @return True if the cell qualifies
      */
     bool isNewFrontierCell(unsigned int idx,
                            const std::vector<bool> &frontier_flag);
 
     /**
      * @brief Basic frontier cost computation (distance vs information gain)
      * @param frontier Frontier to evaluate
      * @return Cost of frontier
      */
     double frontierCost(const Frontier &frontier);
 
     /**
      * @brief Extended cost combining frontier cost and object search score
      * @param frontier Frontier to evaluate
      * @return Augmented cost
      */
     double augmentedFrontierCost(const Frontier &frontier);
 
   private:
     costmap_2d::Costmap2D *costmap_;   ///< Pointer to costmap
     bool use_bfs_;                     ///< Use BFS or DFS
     unsigned char *map_;               ///< Raw costmap data
     unsigned int size_x_, size_y_;     ///< Map dimensions
     double potential_scale_;           ///< Weight for distance cost
     double gain_scale_;                ///< Weight for information gain
     double min_frontier_size_;         ///< Minimum frontier size to consider
     double gamma_;                     ///< Weight for object likelihood score
 
     std::vector<float> object_likelihood_map_; ///< External object search map
     bool has_object_likelihood_map_ = false;   ///< Flag indicating presence of object map
   };
 }
 
 #endif  // TASK_EXPLORATION_FRONTIER_SEARCH_H
 