#include <ros/ros.h>
#include <geometry_msgs/TwistStamped.h>
#include <sensor_msgs/LaserScan.h>

#include <vector>

#include <Eigen/Core>

class ObstacleAvoidance
{

public:

    ObstacleAvoidance() {}

    bool init(const ros::NodeHandle& nh);

    void cmdVelCb(const geometry_msgs::Twist& msg);
    void laserScanCb(const sensor_msgs::LaserScan& msg);

private:


    ros::NodeHandle nh_;
    ros::Publisher  out_vel_pub_;
    ros::Subscriber cmd_vel_sub_;
    ros::Subscriber laserscan_sub_;
    geometry_msgs::Twist out_vel_;

    sensor_msgs::LaserScan scan_msg_;

    std::vector<geometry_msgs::Twist> obstacle_velocities_;
    double obstacle_consideration_range_;

    Eigen::Vector2d obs_;
    Eigen::Vector2d obs_v_;
    Eigen::Vector2d vel_;

};

bool ObstacleAvoidance::init(const ros::NodeHandle& nh)
{
  nh_ = nh;

  std::string cmd_vel_topic, out_vel_topic, laserscan_topic;
  nh_.getParam("/obstacle_avoidance/cmd_vel_topic",   cmd_vel_topic);
  nh_.getParam("/obstacle_avoidance/out_vel_topic",   out_vel_topic);
  nh_.getParam("/obstacle_avoidance/laserscan_topic", laserscan_topic);
  nh_.param("/obstacle_avoidance/obstacle_consideration_range", obstacle_consideration_range_, 1.5);


  if (cmd_vel_topic.empty() || out_vel_topic.empty() || laserscan_topic.empty())
  {
      ROS_ERROR("ROS parameters are not properly initialized. Check topics names.");
      return false;
  }

  cmd_vel_sub_ = nh_.subscribe(cmd_vel_topic, 10, &ObstacleAvoidance::cmdVelCb, this);
  ROS_INFO("Subscribed obstacle avoidance layer to %s topic", cmd_vel_topic.c_str());
  out_vel_pub_ = nh_.advertise<geometry_msgs::Twist>(out_vel_topic, 10);
  ROS_INFO("Obstacle avoidance layer is publishing on %s topic", out_vel_topic.c_str());
  laserscan_sub_ = nh_.subscribe(laserscan_topic, 10, &ObstacleAvoidance::laserScanCb, this);

  return true;
}

void ObstacleAvoidance::laserScanCb(const sensor_msgs::LaserScan& msg)
{
    scan_msg_ = msg;
}

void ObstacleAvoidance::cmdVelCb(const geometry_msgs::Twist& msg)
{   
    // initialize message
    out_vel_ = msg;

    double angle_increment = static_cast<double>(scan_msg_.angle_increment);
    double min_theta = 0;
    double min_range = obstacle_consideration_range_;
    bool obstacle_found = false;
    for (unsigned int i=0; i <scan_msg_.ranges.size(); i++) // Note: single obstacle
    {
        double range = static_cast<double>(scan_msg_.ranges[i]);
        if(range < obstacle_consideration_range_ && range < min_range)
        {
            min_theta = angle_increment * i;
            min_range = range;
            obstacle_found = true;
        }
    }

    vel_.setZero();
    obs_.setZero();
    obs_v_.setZero();

    if (obstacle_found)
    {

        double beta = std::exp((-6.0/obstacle_consideration_range_) * (min_range-obstacle_consideration_range_));

        if(beta>1.0)
          beta = 1.0;

        obs_.x() = min_range * std::cos(min_theta);
        obs_.y() = min_range * std::sin(min_theta);

        vel_.x() = out_vel_.linear.x;
        vel_.y() = out_vel_.linear.y;

        obs_v_ = obs_/(obs_.norm()+0.00001);

        vel_ = vel_ - beta * (obs_v_ * (vel_.dot(obs_v_)));

        out_vel_.linear.x = vel_.x();
        out_vel_.linear.y = vel_.y();
    }

    // TODO add filter

    out_vel_pub_.publish(out_vel_);
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "obstacle_avoidance_node");

    ros::NodeHandle nh("obstacle_avoidance");

    ObstacleAvoidance obstacle_avoidance;
    if(!obstacle_avoidance.init(nh))
      return 1;

    ros::spin();

    return 0;
}
