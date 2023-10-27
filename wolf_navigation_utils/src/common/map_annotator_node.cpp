#include <ros/ros.h>

#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <pcl/common/centroid.h>
#include <pcl/point_cloud.h>
#include <pcl_conversions/pcl_conversions.h>

#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <geometry_msgs/Point.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PoseArray.h>
#include <sensor_msgs/PointCloud2.h>
#include <wolf_msgs/MapAnnotations.h>
#include <ai_utils_msgs/ObjectArray.h>

#include <wolf_controller_utils/converters.h>
#include <wolf_controller_utils/tools.h>
#include <wolf_navigation_utils/common/gps_map_converter.h>

std::string tf_prefix;
std::string camera_frame;
std::string object_frame;
std::string map_frame;
std::string rgbd_pc_topic;
std::string bb_topic;
std::string gps_topic;
std::string utm_frame;
double score_th;
double max_range;
double min_range;
std::vector<std::string> white_list;

ros::Publisher map_annotations_pub;
ros::Publisher merged_cloud_pub;
wolf_navigation_utils::GpsMapConverter::Ptr gps_map_converter;
wolf_msgs::MapAnnotations map_annotations_out;
sensor_msgs::PointCloud2 merged_cloud_out;

bool gps_active = false;
//#define PUBLISH_MERGED_CLOUD // to use for debug

void processDetection(const sensor_msgs::PointCloud2::ConstPtr& cloud_msg, const ai_utils_msgs::ObjectArray::ConstPtr& bb_msg, tf2_ros::Buffer& tf_buffer);
sensor_msgs::PointCloud2 cropPointCloud(const sensor_msgs::PointCloud2::ConstPtr& original_pc, const ai_utils_msgs::Object& bb);
geometry_msgs::PoseStamped getCentroid(sensor_msgs::PointCloud2& original_pc);

template <class Container> 
const bool contains(const Container& container, const typename Container::value_type& element) 
{
    return std::find(container.begin(), container.end(), element) != container.end();
}

int main(int argc, char *argv[])
{
  ros::init(argc, argv, "map_annotator_node");

  ros::NodeHandle nh;
  ros::NodeHandle private_nh("~");

  // FIXME export values
  private_nh.param("tf_prefix",     tf_prefix,       std::string(""));
  wolf_controller_utils::fixTFprefix(tf_prefix);
  private_nh.param("camera_frame",  camera_frame,    tf_prefix + "d435_depth_optical_frame");
  private_nh.param("map_frame",     map_frame,       tf_prefix + std::string("world"));
  private_nh.param("rgbd_pc_topic", rgbd_pc_topic,   tf_prefix + "/d435/depth/points");
  private_nh.param("bb_topic",      bb_topic,        tf_prefix + "/ai_utils_ros/objects");
  private_nh.param("gps_topic",     gps_topic,       tf_prefix + "/gps/fix");
  private_nh.param("utm_frame",     utm_frame,       tf_prefix + std::string("utm"));
  private_nh.param("score_th",      score_th,        0.5);
  private_nh.param("max_range",     max_range,       5.0);
  private_nh.param("min_range",     min_range,       0.5);
  private_nh.param("white_list",    white_list,      white_list);

  std::ostringstream info;

  info << std::endl <<
    "- tf_prefix: "     << tf_prefix     << std::endl <<
    "- camera_frame: "  << camera_frame  << std::endl <<
    "- map_frame: "     << map_frame     << std::endl <<
    "- rgbd_pc_topic: " << rgbd_pc_topic << std::endl <<
    "- bb_topic: "      << bb_topic      << std::endl << 
    "- gps_topic: "     << gps_topic     << std::endl << 
    "- utm_frame: "     << utm_frame     << std::endl <<
    "- score_th:  "     << score_th      << std::endl <<
    "- white_list: "                     << std::endl ;

  for(unsigned int i=0;i<white_list.size();i++)
    info << "   * " << white_list[i] << std::endl;

  ROS_INFO_STREAM("[map_annotator_node] params:" << info.str());

  tf2_ros::Buffer tf_buffer;
  tf2_ros::TransformListener tf_listener(tf_buffer);

  // found objects are published as GPS coordinates and poses in map_frame
  map_annotations_pub = nh.advertise<wolf_msgs::MapAnnotations>("map_annotations", 10);

#ifdef PUBLISH_MERGED_CLOUD
  merged_cloud_pub = nh.advertise<sensor_msgs::PointCloud2>("merged_cloud", 10);
#endif

  gps_map_converter = std::make_shared<wolf_navigation_utils::GpsMapConverter>(nh);
  if(gps_map_converter->init(tf_prefix,gps_topic,map_frame,utm_frame))
  {
    ROS_WARN("[map_annotator_node] GPS topic is available");
    gps_active = true;
  }
  else
  {
    ROS_WARN("[map_annotator_node] GPS topic is not available");
    gps_active = false;
  }

  message_filters::Subscriber<sensor_msgs::PointCloud2> pc_sub(nh, rgbd_pc_topic, 100);
  message_filters::Subscriber<ai_utils_msgs::ObjectArray> bb_sub(nh, bb_topic, 100);

  typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::PointCloud2, ai_utils_msgs::ObjectArray> SyncPolicy;
  // approximateTime takes a queue size as its constructor argument, hence SyncPolicy(10)
  message_filters::Synchronizer<SyncPolicy> sync(SyncPolicy(10), pc_sub, bb_sub);
  sync.registerCallback(boost::bind(&processDetection, _1, _2, boost::ref(tf_buffer)));

  ros::spin();
}


void processDetection(const sensor_msgs::PointCloud2::ConstPtr& cloud_msg, const ai_utils_msgs::ObjectArray::ConstPtr& bb_msg, tf2_ros::Buffer& tf_buffer)
{

#ifdef PUBLISH_MERGED_CLOUD
  auto merged_cloud = std::make_shared<pcl::PCLPointCloud2>();
  auto cropped_cloud = std::make_shared<pcl::PCLPointCloud2>(); 
#endif

  map_annotations_out.annotations.clear();

  for (const auto & box : bb_msg->array)
  {
    // if empty, use all available classes
    if (!white_list.empty() && !contains(white_list,box.type))
      continue;

    // make sure the detection is not a false positive
    if (box.score < score_th)
      continue;

    // take the centroid of the points in the bounding box to get the object's location
    // (we'll need to crop the original point cloud to just the points in the bounding box)
    auto cropped_pc = cropPointCloud(cloud_msg, box);
    auto centroid   = getCentroid(cropped_pc);

#ifdef PUBLISH_MERGED_CLOUD
    pcl_conversions::toPCL(cropped_pc, *cropped_cloud);
    *merged_cloud += *cropped_cloud;
#endif

    // perform the necessary transforms to get the artifact's location with respect to
    // the artifact origin instead of the camera
    auto tf_stamped = wolf_controller_utils::poseStampedToTransformStamped(centroid, camera_frame, object_frame);
    auto map_pose = tf_buffer.transform<geometry_msgs::PoseStamped>(centroid, map_frame, ros::Duration(1.0));

    // check the distances
    if(map_pose.pose.position.x > max_range || map_pose.pose.position.x < min_range)
      continue;

    ROS_DEBUG_STREAM("[map_annotator_node] Detected a " << box.type <<"! Location w.r.t "
      << map_frame << " : "
      << map_pose.pose.position.x << ", "
      << map_pose.pose.position.y << ", "
      << map_pose.pose.position.z
      << " (x,y,z)");

    wolf_msgs::MapAnnotation annotation;

    // save the local pose, type and id
    annotation.pose = map_pose.pose;
    annotation.id   = box.id;
    annotation.type = box.type;

    // convert to GPS coordinates if available
    if(gps_active)
    {
      double lat, lon, yaw;
      if(gps_map_converter->mapToGps(map_pose.pose,lat,lon,yaw))
      {
        annotation.lat  = lat;
        annotation.lon  = lon;
      }
      else
      {
        gps_active = false;
      }
    }

    // add the annotation to the list
    map_annotations_out.annotations.push_back(annotation);
  }

  // publish annotations
  if(map_annotations_out.annotations.size()>0)
  {
    map_annotations_out.header.frame_id = map_frame;
    map_annotations_out.header.seq++;
    map_annotations_out.header.stamp = ros::Time::now();
    map_annotations_pub.publish(map_annotations_out);
  }

  // publish merged cloud
#ifdef PUBLISH_MERGED_CLOUD
    pcl_conversions::fromPCL(*merged_cloud, merged_cloud_out);
    merged_cloud_pub.publish(merged_cloud_out);
#endif
}

sensor_msgs::PointCloud2 cropPointCloud(const sensor_msgs::PointCloud2::ConstPtr& original_pc, const ai_utils_msgs::Object& bb)
{
  sensor_msgs::PointCloud2 modified_pc;
  modified_pc.header = original_pc->header;
  modified_pc.fields = original_pc->fields;
  modified_pc.is_bigendian = original_pc->is_bigendian;
  modified_pc.point_step = original_pc->point_step;
  modified_pc.is_dense = original_pc->is_dense;  

  int center_x    = int(bb.centroid[0]);
  int center_y    = int(bb.centroid[1]);
  int box_width   = int(bb.size[0]);
  int box_height  = int(bb.size[1]);
  int xmin        = int(center_x - box_width  / 2.0);
  int xmax        = int(center_x + box_width  / 2.0);
  int ymin        = int(center_y - box_height / 2.0);
  int ymax        = int(center_y + box_height / 2.0);

  modified_pc.height = box_height  + 1;
  modified_pc.width  = box_width   + 1;
  modified_pc.row_step = modified_pc.width * modified_pc.point_step;

  // cropping
  for (size_t r = ymin; r <= ymax; ++r)
  {
    for (size_t c = xmin; c <= xmax; ++c)
    {
      size_t start = (r * original_pc->row_step) + (c * original_pc->point_step);
      size_t end = start + original_pc->point_step;
      for (size_t i = start; i < end; ++i)
      {
        modified_pc.data.push_back(original_pc->data[i]);
      }
    }
  }

  ROS_DEBUG_STREAM("[map_annotator_node] Cropping info " 
  << "center_x " << center_x << ", "
  << "center_y " << center_y << ", "
  << "box_width "  << box_width  << ", "
  << "box_height " << box_height << ", "
  << "xmin " << xmin << ", "
  << "xmax " << xmax << ", "
  << "ymin " << ymin << ", "
  << "ymax " << ymax << ", "
  << "point_step " << modified_pc.point_step << ", "
  << "row_step "   << modified_pc.row_step   << ", "    
  << "original_pc.data.size() " <<  original_pc->data.size() << ", "
  << "modified_pc.data.size() " <<  modified_pc.data.size()     );

  return modified_pc;
}

geometry_msgs::PoseStamped getCentroid(sensor_msgs::PointCloud2& original_pc)
{
  // convert to PCL data type
  auto cloud = std::make_shared<pcl::PCLPointCloud2>();
  pcl_conversions::toPCL(original_pc, *cloud);
  pcl::PointCloud<pcl::PointXYZ> pclObj;
  pcl::fromPCLPointCloud2(*cloud, pclObj);

  // save all points in the point cloud to a centroid object
  pcl::CentroidPoint<pcl::PointXYZ> centroid;
  for (auto &p : pclObj.points)
  {
    if (isinf(p.x) || isinf(p.y) || isinf(p.z) || isnan(p.x) || isnan(p.y) || isnan(p.z))
    {
      continue;
    }
    centroid.add(p);
  }

  // extract the centroid
  pcl::PointXYZ location;
  centroid.get(location);

  geometry_msgs::PoseStamped p;
  p.header.frame_id = camera_frame;
  p.header.stamp = ros::Time::now();
  p.pose.position.x = location.x;
  p.pose.position.y = location.y;
  p.pose.position.z = location.z;
  p.pose.orientation.x = 0.0;
  p.pose.orientation.y = 0.0;
  p.pose.orientation.z = 0.0;
  p.pose.orientation.w = 1.0;

  return p;
}
