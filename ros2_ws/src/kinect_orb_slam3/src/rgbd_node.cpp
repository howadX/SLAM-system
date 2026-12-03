#include <System.h>
#include <cv_bridge/cv_bridge.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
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
    if (vocabulary.empty() || settings.empty() || max_delta <= 0.0)
      throw std::runtime_error("Set vocabulary, settings and a positive max_delta_sec");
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
      auto color = cv_bridge::toCvShare(rgb, "rgb8");
      auto range = cv_bridge::toCvShare(depth, "16UC1");
      slam_->TrackRGBD(color->image, range->image, rclcpp::Time(rgb->header.stamp).seconds());
      if (++frames_ == 1) RCLCPP_INFO(get_logger(), "First RGB-D pair processed");
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
                           "Processed %zu RGB-D pairs; tracking state %d (2 = OK)",
                           frames_, slam_->GetTrackingState());
    } catch (const cv_bridge::Exception& e) { RCLCPP_ERROR(get_logger(), "Image conversion failed: %s", e.what()); }
  }
  message_filters::Subscriber<Image> rgb_, depth_;
  std::shared_ptr<message_filters::Synchronizer<Policy>> sync_;
  std::unique_ptr<ORB_SLAM3::System> slam_;
  size_t frames_ = 0;
};
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try { rclcpp::spin(std::make_shared<RgbdNode>()); }
  catch (const std::exception& e) { RCLCPP_FATAL(rclcpp::get_logger("kinect_orb_slam3"), "%s", e.what()); rclcpp::shutdown(); return 1; }
  rclcpp::shutdown();
}
