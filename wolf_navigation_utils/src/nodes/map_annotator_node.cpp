#include <ros/ros.h>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/PointCloud2.h>
#include <visualization_msgs/Marker.h>

#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/highgui/highgui.hpp>

#include <wolf_msgs/MapAnnotations.h>
#include <wolf_msgs/ImageOverlay.h>
#include <wolf_msgs/ImageOverlayArray.h>
#include <ai_utils_msgs/ObjectArray.h>
#include <wolf_controller_utils/tools.h>
#include <wolf_navigation_utils/common/gps_map_converter.h>
#include <wolf_navigation_utils/common/map_annotator.h>

#include <unordered_set>
#include <set>

// Globals
std::string tf_prefix, map_frame, utm_frame;
std::string rgbd_pc_topic, bb_topic, gps_topic, image_topic;
double score_th, lost_object_timeout, duplicate_radius;
int min_observations;
bool publish_markers;
bool publish_image_overlays;
bool use_synchronizer;  // NEW PARAM
std::vector<std::string> white_list;
std::unordered_set<int> saved_ids;

ros::Publisher map_annotations_pub, marker_pub, image_overlay_pub;
wolf_navigation_utils::GpsMapConverter::Ptr gps_map_converter;
wolf_msgs::MapAnnotations map_annotations_out;
ObjectTracker tracker;
tf2_ros::Buffer* tf_buffer_ptr;

// Cached messages for non-synchronized mode
sensor_msgs::PointCloud2::ConstPtr last_cloud;
ai_utils_msgs::ObjectArray::ConstPtr last_bb;
sensor_msgs::Image::ConstPtr last_image;

// -------------------------------------------------------------------------
// Helper function
template <class Container>
bool contains(const Container& container, const typename Container::value_type& element) {
  return std::find(container.begin(), container.end(), element) != container.end();
}

// -------------------------------------------------------------------------
// Publish marker visualization
void publishMarker(int id, const geometry_msgs::Pose& pose, const std::string& label, bool is_active, const std::string& frame) {
  double timeout = (lost_object_timeout > 0.0) ? lost_object_timeout : 0.0;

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
  marker.color.r = is_active ? 0.0 : 1.0;
  marker.color.g = is_active ? 1.0 : 0.0;
  marker.color.b = 0.0;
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

// -------------------------------------------------------------------------
// Main detection processing
void processDetection(const sensor_msgs::PointCloud2::ConstPtr& cloud_msg,
  const ai_utils_msgs::ObjectArray::ConstPtr& bb_msg,
  const sensor_msgs::Image::ConstPtr& image_msg,
  tf2_ros::Buffer& tf_buffer) {

  std::set<int> currently_detected;
  map_annotations_out.annotations.clear();
  wolf_msgs::ImageOverlayArray overlay_array;

  cv_bridge::CvImagePtr cv_ptr;
  try {
    cv_ptr = cv_bridge::toCvCopy(image_msg, sensor_msgs::image_encodings::BGR8);
  } catch (cv_bridge::Exception& e) {
    ROS_WARN_STREAM("CV bridge error: " << e.what());
    return;
  }

  for (const auto& box : bb_msg->array) {
    if (!white_list.empty() && !contains(white_list, box.type)) continue;
    if (box.score < score_th) continue;

    auto cropped_pc = cropPointCloud(cloud_msg, box);
    auto centroid = getCentroid(cropped_pc);
    centroid.header.frame_id = tf_prefix + centroid.header.frame_id;

    geometry_msgs::PoseStamped map_pose;
    try {
      map_pose = tf_buffer.transform<geometry_msgs::PoseStamped>(centroid, map_frame, ros::Duration(1.0));
    } catch (tf2::TransformException &ex) {
      ROS_WARN_STREAM_THROTTLE(1.0, "TF transform failed: " << ex.what());
      continue;
    }

    int tracked_id = tracker.update(box.id, map_pose.pose, ros::Time::now(), box.type);
    if (tracked_id == -1) continue;

    currently_detected.insert(tracked_id);

    wolf_msgs::MapAnnotation annotation;
    annotation.pose = tracker.getPose(tracked_id);
    annotation.id = tracked_id;
    annotation.type = box.type;
    double lat = 0.0;
    double lon = 0.0;
    double yaw = 0.0;

    if(gps_map_converter->isGpsEnabled())
      gps_map_converter->mapToGps(annotation.pose,lat,lon,yaw);

    annotation.lat = lat;
    annotation.lon = lon;
    annotation.score = box.score;

    map_annotations_out.annotations.push_back(annotation);

    if (publish_markers)
      publishMarker(tracked_id, annotation.pose, box.type, true, map_frame);

    if (publish_image_overlays) 
    {
      int x = static_cast<int>(box.centroid[0] - box.size[0] / 2.0f);
      int y = static_cast<int>(box.centroid[1] - box.size[1] / 2.0f);
      int w = static_cast<int>(box.size[0]);
      int h = static_cast<int>(box.size[1]);

      x = std::max(0, x);
      y = std::max(0, y);
      w = std::min(cv_ptr->image.cols - x, w);
      h = std::min(cv_ptr->image.rows - y, h);

      if (w <= 0 || h <= 0) {
        ROS_WARN_STREAM("Invalid crop size for overlay image (ID " << tracked_id << "), skipping.");
        continue;
      }

      cv::Mat cropped = cv_ptr->image(cv::Rect(x, y, w, h));

      const int MIN_SIZE = 32;
      if (cropped.cols < MIN_SIZE || cropped.rows < MIN_SIZE) {
        int new_w = std::max(MIN_SIZE, cropped.cols);
        int new_h = std::max(MIN_SIZE, cropped.rows);
        cv::resize(cropped, cropped, cv::Size(new_w, new_h), 0, 0, cv::INTER_LINEAR);
        ROS_WARN_STREAM("Resized small crop to: " << new_w << "x" << new_h);
      }

      if (cropped.empty() || cropped.cols == 0 || cropped.rows == 0) {
        ROS_WARN_STREAM("Cropped image is empty for ID " << tracked_id << ", skipping.");
        continue;
      }

      cv::Mat converted;
      cv::cvtColor(cropped, converted, cv::COLOR_BGR2RGBA);

      if (converted.empty() || converted.cols == 0 || converted.rows == 0) {
        ROS_WARN_STREAM("Converted overlay image is empty for ID " << tracked_id << ", skipping.");
        continue;
      }

      cv_bridge::CvImage out_msg;
      out_msg.header = image_msg->header;
      out_msg.encoding = sensor_msgs::image_encodings::RGBA8;
      out_msg.image = converted;

      sensor_msgs::Image ros_image;
      out_msg.toImageMsg(ros_image);

      if (ros_image.width == 0 || ros_image.height == 0 || ros_image.data.empty()) {
        ROS_WARN_STREAM("ROS overlay image has invalid dimensions or empty data for ID " << tracked_id << ", skipping.");
        continue;
      }

      wolf_msgs::ImageOverlay overlay;
      overlay.id = tracked_id;
      overlay.pose = annotation.pose;
      overlay.label = box.type;
      overlay.image = ros_image;
      overlay_array.overlays.push_back(overlay);

      if (saved_ids.find(tracked_id) == saved_ids.end()) {
        std::string file_path = "/tmp/" + box.type + "_" + std::to_string(tracked_id) + ".png";
        try {
          cv::imwrite(file_path, cropped);
          ROS_INFO_STREAM("Saved cropped image to: " << file_path);
          saved_ids.insert(tracked_id);  // Mark as saved
        } catch (const cv::Exception& e) {
          ROS_WARN_STREAM("Failed to save cropped image: " << e.what());
        }
      }

    }
  }

  for (const auto& lost : tracker.getLostObjects(ros::Time::now(), currently_detected)) {
    int id;
    geometry_msgs::Pose pose;
    std::string label;
    std::tie(id, pose, label) = lost;
    publishMarker(id, pose, label, false, map_frame);
  }

  if (!map_annotations_out.annotations.empty()) {
    map_annotations_out.header.frame_id = map_frame;
    map_annotations_out.header.seq++;
    map_annotations_out.header.stamp = ros::Time::now();
    map_annotations_pub.publish(map_annotations_out);
  }

  if (publish_image_overlays && !overlay_array.overlays.empty()) {
    image_overlay_pub.publish(overlay_array);
  }
}

// -------------------------------------------------------------------------
// Non-synchronized callbacks
void cloudCb(const sensor_msgs::PointCloud2::ConstPtr& msg) { last_cloud = msg; }
void bbCb(const ai_utils_msgs::ObjectArray::ConstPtr& msg) { last_bb = msg; }
void imageCb(const sensor_msgs::Image::ConstPtr& msg) { 
    last_image = msg;
    if(last_cloud && last_bb && last_image) {
        processDetection(last_cloud, last_bb, last_image, *tf_buffer_ptr);
    }
}

// -------------------------------------------------------------------------
int main(int argc, char *argv[]) {
  ros::init(argc, argv, "map_annotator_node");
  ros::NodeHandle nh, private_nh("~");

  private_nh.param("tf_prefix", tf_prefix, std::string(""));
  wolf_controller_utils::fixTFprefix(tf_prefix);
  private_nh.param("map_frame", map_frame, std::string("map"));
  private_nh.param("utm_frame", utm_frame, std::string("utm"));
  private_nh.param("rgbd_pc_topic", rgbd_pc_topic, std::string("camera/points"));
  private_nh.param("bb_topic", bb_topic, std::string("ai_utils_ros/objects"));
  private_nh.param("gps_topic", gps_topic, std::string("gps/fix"));
  private_nh.param("image_topic", image_topic, std::string("camera/image_raw"));
  private_nh.param("score_th", score_th, 0.8);
  private_nh.param("white_list", white_list, std::vector<std::string>());
  private_nh.param("publish_markers", publish_markers, true);
  private_nh.param("publish_image_overlays", publish_image_overlays, true);
  private_nh.param("lost_object_timeout", lost_object_timeout, -1.0);
  private_nh.param("duplicate_radius", duplicate_radius, 3.0);
  private_nh.param("min_observations", min_observations, 10);
  private_nh.param("use_synchronizer", use_synchronizer, false);

  // Adjust frames
  map_frame = tf_prefix + map_frame;
  utm_frame = tf_prefix + utm_frame;

  tracker = ObjectTracker(lost_object_timeout, duplicate_radius, min_observations);

  tf2_ros::Buffer tf_buffer;
  tf2_ros::TransformListener tf_listener(tf_buffer);
  tf_buffer_ptr = &tf_buffer;

  map_annotations_pub = nh.advertise<wolf_msgs::MapAnnotations>("map_annotations", 10);

  if (publish_markers)
    marker_pub = nh.advertise<visualization_msgs::Marker>("object_markers", 10);
  if (publish_image_overlays)
    image_overlay_pub = nh.advertise<wolf_msgs::ImageOverlayArray>("image_overlays", 10);

  gps_map_converter = std::make_shared<wolf_navigation_utils::GpsMapConverter>(nh);
  gps_map_converter->init(tf_prefix, gps_topic, map_frame, utm_frame);

  if(use_synchronizer) {
      ROS_INFO("Running in SYNCHRONIZED mode");
      message_filters::Subscriber<sensor_msgs::PointCloud2> pc_sub(nh, rgbd_pc_topic, 100);
      message_filters::Subscriber<ai_utils_msgs::ObjectArray> bb_sub(nh, bb_topic, 100);
      message_filters::Subscriber<sensor_msgs::Image> rgb_sub(nh, image_topic, 100);

      using SyncPolicy = message_filters::sync_policies::ApproximateTime<
          sensor_msgs::PointCloud2, ai_utils_msgs::ObjectArray, sensor_msgs::Image>;
      message_filters::Synchronizer<SyncPolicy> sync(SyncPolicy(10), pc_sub, bb_sub, rgb_sub);
      sync.registerCallback(boost::bind(&processDetection, _1, _2, _3, boost::ref(tf_buffer)));

      ros::spin();
  } else {
      ROS_INFO("Running in NON-SYNCHRONIZED mode");
      ros::Subscriber sub1 = nh.subscribe(rgbd_pc_topic, 10, cloudCb);
      ros::Subscriber sub2 = nh.subscribe(bb_topic, 10, bbCb);
      ros::Subscriber sub3 = nh.subscribe(image_topic, 10, imageCb);
      ros::spin();
  }

  return 0;
}
