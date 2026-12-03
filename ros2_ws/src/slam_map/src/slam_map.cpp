#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <rtabmap_msgs/msg/map_graph.hpp>

class SlamMapNode final : public rclcpp::Node {
public:
  SlamMapNode() : Node("slam_map") {
    const auto topic = declare_parameter<std::string>(
        "map_graph_topic", "/rtabmap/mapGraph");

    // RTAB-Map обычно публикует граф с transient-local durability.
    auto qos = rclcpp::QoS(rclcpp::KeepLast(1))
                   .reliable()
                   .transient_local();

    graph_subscription_ = create_subscription<rtabmap_msgs::msg::MapGraph>(
        topic, qos,
        [this](rtabmap_msgs::msg::MapGraph::ConstSharedPtr graph) {
          RCLCPP_INFO_THROTTLE(
              get_logger(), *get_clock(), 5000,
              "Получен граф карты: %zu поз, %zu связей",
              graph->poses.size(), graph->links.size());

          // Следующий шаг: передать граф в слой состояния карты.
          // map_store_.update_graph(*graph);
        });

    RCLCPP_INFO(get_logger(), "Ожидаю граф RTAB-Map: %s", topic.c_str());
  }

private:
  rclcpp::Subscription<rtabmap_msgs::msg::MapGraph>::SharedPtr
      graph_subscription_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SlamMapNode>());
  rclcpp::shutdown();
  return 0;
}
