#include <ros/ros.h>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <wolf_msgs/MapAnnotations.h>
#include <ai_utils_msgs/ObjectArray.h>
#include <sensor_msgs/PointCloud2.h>
#include <wolf_controller_utils/tools.h>
#include <wolf_navigation_utils/common/gps_map_converter.h>
#include <wolf_navigation_utils/common/map_annotator.h>

// Globals
std::string tf_prefix, camera_frame, map_frame, utm_frame;
std::string rgbd_pc_topic, bb_topic, gps_topic;
double score_th, lost_object_timeout, duplicate_radius;
int min_observations;
bool publish_markers;
std::vector<std::string> white_list;

ros::Publisher map_annotations_pub, marker_pub;
wolf_navigation_utils::GpsMapConverter::Ptr gps_map_converter;
wolf_msgs::MapAnnotations map_annotations_out;
bool gps_active = false;
ObjectTracker tracker;

// Helpers
template <class Container>
bool contains(const Container& container, const typename Container::value_type& element) {
  return std::find(container.begin(), container.end(), element) != container.end();
}

void publishMarker(int id, const geometry_msgs::Pose& pose, const std::string& label, bool is_active, const std::string& frame) {

  double timeout = 0.0;
  if(lost_object_timeout > 0.0)
    timeout = lost_object_timeout;

  visualization_msgs::Marker marker;
  marker.header.frame_id = frame;
  marker.header.stamp = ros::Time::now();
  marker.ns = "detected_objects";
  marker.id = id;
  marker.type = visualization_msgs::Marker::SPHERE;
  marker.action = visualization_msgs::Marker::ADD;
  marker.pose = pose;
  marker.scale.x = marker.scale.y = marker.scale.z = 0.2;
  marker.color.a = 1.0;

  if (is_active) {
    marker.color.r = 0.0;
    marker.color.g = 1.0;
    marker.color.b = 0.0;
  } else {
    marker.color.r = 1.0;
    marker.color.g = 0.0;
    marker.color.b = 0.0;
  }

  marker.lifetime = ros::Duration(timeout);
  marker_pub.publish(marker);

  visualization_msgs::Marker label_marker;
  label_marker.header = marker.header;
  label_marker.ns = "detected_objects_labels";
  label_marker.id = 10000 + id;
  label_marker.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
  label_marker.action = visualization_msgs::Marker::ADD;
  label_marker.pose = pose;
  label_marker.pose.position.z += 0.4;
  label_marker.scale.z = 0.3;
  label_marker.color.a = 1.0;
  label_marker.color.r = label_marker.color.g = label_marker.color.b = 1.0;
  label_marker.text = label + "_" + std::to_string(id);
  label_marker.lifetime = marker.lifetime;
  marker_pub.publish(label_marker);
}

void processDetection(const sensor_msgs::PointCloud2::ConstPtr& cloud_msg,
                      const ai_utils_msgs::ObjectArray::ConstPtr& bb_msg,
                      tf2_ros::Buffer& tf_buffer) {
  std::set<int> currently_detected;
  map_annotations_out.annotations.clear();

  for (const auto & box : bb_msg->array) {
    if (!white_list.empty() && !contains(white_list, box.type)) continue;
    if (box.score < score_th) continue;

    auto cropped_pc = cropPointCloud(cloud_msg, box);
    auto centroid = getCentroid(cropped_pc);

    geometry_msgs::PoseStamped map_pose;
    try {
      map_pose = tf_buffer.transform<geometry_msgs::PoseStamped>(centroid, map_frame, ros::Duration(1.0));
    } catch (tf2::TransformException &ex) {
      ROS_WARN_STREAM_THROTTLE(1.0, "TF transform failed: " << ex.what());
      continue;
    }

    int tracked_id = tracker.update(box.id, map_pose.pose, ros::Time::now(), box.type);

    if(tracked_id == -1)
      return;

    currently_detected.insert(tracked_id);

    wolf_msgs::MapAnnotation annotation;
    annotation.pose = tracker.getPose(tracked_id);
    annotation.id = tracked_id;
    annotation.type = box.type;
    map_annotations_out.annotations.push_back(annotation);

    if (publish_markers)
      publishMarker(tracked_id, annotation.pose, box.type, true, map_frame);
  }

  for (const auto& lost : tracker.getLostObjects(ros::Time::now(), currently_detected)) {
    int id;
    geometry_msgs::Pose pose;
    std::string label;
    std::tie(id, pose, label) = lost;

    if (publish_markers)
      publishMarker(id, pose, label, false, map_frame);
  }

  if (!map_annotations_out.annotations.empty()) {
    map_annotations_out.header.frame_id = map_frame;
    map_annotations_out.header.seq++;
    map_annotations_out.header.stamp = ros::Time::now();
    map_annotations_pub.publish(map_annotations_out);
  }
}

int main(int argc, char *argv[]) {
  ros::init(argc, argv, "map_annotator_node");
  ros::NodeHandle nh, private_nh("~");

  private_nh.param("tf_prefix", tf_prefix, std::string(""));
  wolf_controller_utils::fixTFprefix(tf_prefix);
  private_nh.param("camera_frame", camera_frame, tf_prefix + "camera_depth_optical_frame");
  private_nh.param("map_frame", map_frame, tf_prefix + "map");
  private_nh.param("utm_frame", utm_frame, tf_prefix + "utm");
  private_nh.param("rgbd_pc_topic", rgbd_pc_topic, std::string("camera/depth/points"));
  private_nh.param("bb_topic", bb_topic, std::string("ai_utils_ros/objects"));
  private_nh.param("gps_topic", gps_topic, std::string("gps/fix"));
  private_nh.param("score_th", score_th, 0.5);
  private_nh.param("white_list", white_list, std::vector<std::string>());
  private_nh.param("publish_markers", publish_markers, true);
  private_nh.param("lost_object_timeout", lost_object_timeout, -1.0);
  private_nh.param("duplicate_radius", duplicate_radius, 3.0);
  private_nh.param("min_observations", min_observations, 10);

  tracker = ObjectTracker(lost_object_timeout, duplicate_radius, min_observations);

  tf2_ros::Buffer tf_buffer;
  tf2_ros::TransformListener tf_listener(tf_buffer);

  map_annotations_pub = nh.advertise<wolf_msgs::MapAnnotations>("map_annotations", 10);
  marker_pub = nh.advertise<visualization_msgs::Marker>("object_markers", 10);

  gps_map_converter = std::make_shared<wolf_navigation_utils::GpsMapConverter>(nh);
  gps_active = gps_map_converter->init("", gps_topic, map_frame, utm_frame);

  message_filters::Subscriber<sensor_msgs::PointCloud2> pc_sub(nh, rgbd_pc_topic, 100);
  message_filters::Subscriber<ai_utils_msgs::ObjectArray> bb_sub(nh, bb_topic, 100);

  using SyncPolicy = message_filters::sync_policies::ApproximateTime<sensor_msgs::PointCloud2, ai_utils_msgs::ObjectArray>;
  message_filters::Synchronizer<SyncPolicy> sync(SyncPolicy(10), pc_sub, bb_sub);
  sync.registerCallback(boost::bind(&processDetection, _1, _2, boost::ref(tf_buffer)));

  ros::spin();
  return 0;
}
