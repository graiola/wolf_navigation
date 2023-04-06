#include <ros/ros.h>
#include <geometry_msgs/TwistStamped.h>
#include <sensor_msgs/LaserScan.h>

#include <vector>

class ObstacleAvoidance
{

public:

    ObstacleAvoidance(const ros::NodeHandle& nh);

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
    float obstacle_consideration_range_;

};

ObstacleAvoidance::ObstacleAvoidance(const ros::NodeHandle& nh)
  :nh_(nh)
{
  std::string cmd_vel_topic, out_vel_topic, laserscan_topic;
  //nh_.getParam("/obstacle_avoidance/cmd_vel_topic", cmd_vel_topic);
  //nh_.getParam("/obstacle_avoidance/out_vel_topic", out_vel_topic);
  //nh_.getParam("/obstacle_avoidance/laserscan_topic", laserscan_topic);
  //nh_.getParam("/obstacle_avoidance/obstacle_consideration_range", obstacle_consideration_range_);

  // FIXME
  cmd_vel_topic = "/spot/wolf_controller/keyboard";
  out_vel_topic = "/spot/wolf_controller/keyboard_filt";
  laserscan_topic = "/scan";
  obstacle_consideration_range_ = 1.0;


  if (cmd_vel_topic.empty() || out_vel_topic.empty() || laserscan_topic.empty())
  {
      ROS_ERROR("Ros parameters are not properly initialized. Check topics names.");
      exit(1); // TODO fix
  }

  cmd_vel_sub_ = nh_.subscribe(cmd_vel_topic, 10, &ObstacleAvoidance::cmdVelCb, this);
  ROS_INFO("Subscribed obstacle avoidance layer to %s topic", cmd_vel_topic.c_str());
  out_vel_pub_ = nh_.advertise<geometry_msgs::Twist>(out_vel_topic, 10);
  ROS_INFO("Obstacle avoidance layer is publishing on %s topic", out_vel_topic.c_str());
  laserscan_sub_ = nh_.subscribe(laserscan_topic, 10, &ObstacleAvoidance::laserScanCb, this);

}

// * laser scan is behind the robot and starts from -pi and goes to pi
void ObstacleAvoidance::laserScanCb(const sensor_msgs::LaserScan& msg)
{
    scan_msg_ = msg;
}


void ObstacleAvoidance::cmdVelCb(const geometry_msgs::Twist& msg)
{   
    // initialize message
    out_vel_ = msg;

    float angle_increment = scan_msg_.angle_increment;

    int idx = 0;
    float min_theta = 0;
    float min_range = obstacle_consideration_range_;
    bool obstacle_found = false;
    for (float range : scan_msg_.ranges) // Note: single obstacle
    {
        if(range < scan_msg_.range_max && range > scan_msg_.range_min) // Note: values < range_min or > range_max should be discarded
          if(range < obstacle_consideration_range_ && range < min_range)
          {
              min_theta = angle_increment * idx;
              min_range = range;
              obstacle_found = true;
          }
        idx++;
    }

    if (obstacle_found)
    {

        double beta = std::exp(-6.0/static_cast<double>(obstacle_consideration_range_ * min_range));

        std::cout << beta << std::endl;

        out_vel_.linear.x = out_vel_.linear.x * (1.0 - beta * std::cos(static_cast<double>(min_theta)));
        out_vel_.linear.y = out_vel_.linear.y * (1.0 - beta * std::sin(static_cast<double>(min_theta)));
    }

    // TODO add filter

    out_vel_pub_.publish(out_vel_);
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "obstacle_avoidance_node");

    std::string ns = "obstacle_avoidance";
    ros::NodeHandle nh(ns);

    ObstacleAvoidance obstacle_avoidance(nh);

    ros::spin();
}
