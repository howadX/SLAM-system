#include <System.h>
#include <cv_bridge/cv_bridge.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/int32.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>

using Image = sensor_msgs::msg::Image;
using Policy = message_filters::sync_policies::ApproximateTime<Image, Image>;

class RgbdNode final : public rclcpp::Node {
 public:
  RgbdNode() : Node("kinect_orb_slam3") {
    const auto vocabulary = declare_parameter<std::string>("vocabulary", "");
    const auto settings = declare_parameter<std::string>("settings", "");
    const auto max_delta = declare_parameter<double>("max_delta_sec", 0.03);
    const auto viewer = declare_parameter<bool>("viewer", true);
    publish_tf_ = declare_parameter<bool>("publish_tf", true);
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    camera_frame_ = declare_parameter<std::string>("camera_frame", "kinect_rgb");
    const auto max_path = declare_parameter<int>("max_path_poses", 2000);
    const auto map_period = declare_parameter<double>("map_publish_period_sec", 1.0);
    if (vocabulary.empty() || settings.empty() || !std::isfinite(max_delta) || max_delta <= 0.0 ||
        map_frame_.empty() || camera_frame_.empty() || map_frame_ == camera_frame_ ||
        max_path <= 0 || !std::isfinite(map_period) || map_period <= 0.0)
      throw std::runtime_error("Invalid vocabulary, settings, frames, or publication parameters");
    max_path_ = static_cast<size_t>(max_path);
    map_period_ = map_period;
    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/orb_slam3/pose", 10);
    path_pub_ = create_publisher<nav_msgs::msg::Path>("/orb_slam3/path", 10);
    cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/orb_slam3/map_points", 10);
    state_pub_ = create_publisher<std_msgs::msg::Int32>("/orb_slam3/tracking_state", 10);
    tf_pub_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    path_.header.frame_id = map_frame_;
    slam_ = std::make_unique<ORB_SLAM3::System>(vocabulary, settings, ORB_SLAM3::System::RGBD, viewer);
    rgb_.subscribe(this, "/kinect/image_raw", rmw_qos_profile_sensor_data);
    depth_.subscribe(this, "/kinect/depth/image_raw", rmw_qos_profile_sensor_data);
    Policy policy(20);
    policy.setMaxIntervalDuration(rclcpp::Duration::from_seconds(max_delta));
    sync_ = std::make_shared<message_filters::Synchronizer<Policy>>(policy);
    sync_->connectInput(rgb_, depth_);
    sync_->registerCallback(std::bind(&RgbdNode::frame, this, std::placeholders::_1, std::placeholders::_2));
    RCLCPP_INFO(get_logger(), "RGB-D subscriptions ready; maximum timestamp difference %.3f s", max_delta);
  }
  ~RgbdNode() override { if (slam_) slam_->Shutdown(); }
 private:
  void frame(const Image::ConstSharedPtr& rgb, const Image::ConstSharedPtr& depth) {
    try {
      if (rgb->encoding != "rgb8" || depth->encoding != "16UC1" || rgb->width != 640 || rgb->height != 480 || depth->width != 640 || depth->height != 480) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Expected 640x480 rgb8 and 16UC1 images");
        return;
      }
      if (rgb->header.frame_id != camera_frame_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "RGB frame_id differs from camera_frame; refusing to publish an incorrect TF");
        return;
      }
      auto color = cv_bridge::toCvShare(rgb, "rgb8");
      auto range = cv_bridge::toCvShare(depth, "16UC1");
      const auto tcw = slam_->TrackRGBD(color->image, range->image, rclcpp::Time(rgb->header.stamp).seconds());
      const int state = slam_->GetTrackingState();
      std_msgs::msg::Int32 state_msg;
      state_msg.data = state;
      state_pub_->publish(state_msg);
      if (++frames_ == 1) RCLCPP_INFO(get_logger(), "First RGB-D pair processed");
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
                           "Processed %zu RGB-D pairs; tracking state %d (2 = OK)", frames_, state);
      if (state != ORB_SLAM3::Tracking::OK) {
        // A later relocalization or reset may change the active map reference frame.
        if (tracking_ok_) { path_.poses.clear(); path_.header.stamp = rgb->header.stamp; path_pub_->publish(path_); }
        tracking_ok_ = false;
        return;
      }
      tracking_ok_ = true;
      const auto twc = tcw.inverse();
      const auto position = twc.translation();
      const auto orientation = twc.unit_quaternion();
      if (!position.allFinite() || !orientation.coeffs().allFinite()) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Ignoring non-finite pose");
        return;
      }
      // Obtain map id every frame so the trajectory cannot join independent maps.
      const auto current_map_id = slam_->GetCurrentMapId();
      if (map_id_ != current_map_id) {
        map_id_ = current_map_id;
        path_.poses.clear();
        last_map_stamp_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
        RCLCPP_INFO(get_logger(), "Active ORB-SLAM3 map id: %lu", map_id_);
      }
      geometry_msgs::msg::PoseStamped pose;
      pose.header.stamp = rgb->header.stamp;
      pose.header.frame_id = map_frame_;
      pose.pose.position.x = position.x(); pose.pose.position.y = position.y(); pose.pose.position.z = position.z();
      pose.pose.orientation.x = orientation.x(); pose.pose.orientation.y = orientation.y();
      pose.pose.orientation.z = orientation.z(); pose.pose.orientation.w = orientation.w();
      pose_pub_->publish(pose);
      geometry_msgs::msg::TransformStamped tf;
      tf.header = pose.header; tf.child_frame_id = camera_frame_;
      tf.transform.translation.x = position.x(); tf.transform.translation.y = position.y(); tf.transform.translation.z = position.z();
      tf.transform.rotation = pose.pose.orientation;
      if (publish_tf_) tf_pub_->sendTransform(tf);
      path_.header.stamp = pose.header.stamp;
      path_.poses.push_back(pose);
      if (path_.poses.size() > max_path_) path_.poses.erase(path_.poses.begin());
      path_pub_->publish(path_);
      const rclcpp::Time stamp(rgb->header.stamp, RCL_ROS_TIME);
      if (last_map_stamp_.nanoseconds() == 0 || stamp < last_map_stamp_ || (stamp - last_map_stamp_).seconds() >= map_period_) {
        const auto snapshot = slam_->GetCurrentMapPointSnapshot();
        if (snapshot.first == map_id_) {
          publish_map(snapshot.second, pose.header);
          last_map_stamp_ = stamp;
        }
      }
    } catch (const cv_bridge::Exception& e) { RCLCPP_ERROR(get_logger(), "Image conversion failed: %s", e.what()); }
  }
  void publish_map(const std::vector<Eigen::Vector3f>& points, const std_msgs::msg::Header& header) {
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header = header;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    size_t count = 0;
    for (const auto& point : points) if (point.allFinite()) ++count;
    modifier.resize(count);
    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
    for (const auto& point : points) {
      if (!point.allFinite()) continue;
      *x = point.x(); *y = point.y(); *z = point.z(); ++x; ++y; ++z;
    }
    cloud.is_dense = true;
    cloud_pub_->publish(cloud);
  }
  message_filters::Subscriber<Image> rgb_, depth_;
  std::shared_ptr<message_filters::Synchronizer<Policy>> sync_;
  std::unique_ptr<ORB_SLAM3::System> slam_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr state_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_pub_;
  nav_msgs::msg::Path path_;
  std::string map_frame_, camera_frame_;
  size_t frames_ = 0, max_path_ = 2000;
  unsigned long map_id_ = std::numeric_limits<unsigned long>::max();
  bool tracking_ok_ = false;
  bool publish_tf_ = true;
  double map_period_ = 1.0;
  rclcpp::Time last_map_stamp_{0, 0, RCL_ROS_TIME};
};
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try { rclcpp::spin(std::make_shared<RgbdNode>()); }
  catch (const std::exception& e) { RCLCPP_FATAL(rclcpp::get_logger("kinect_orb_slam3"), "%s", e.what()); rclcpp::shutdown(); return 1; }
  rclcpp::shutdown();
}
