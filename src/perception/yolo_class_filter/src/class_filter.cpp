#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "yolo_msgs/msg/detection_array.hpp"
#include "yolo_msgs/msg/detection.hpp"

using namespace std::placeholders;
using namespace std::chrono_literals;

class ClassFilterNode : public rclcpp::Node
{
public:
  ClassFilterNode();

  void detections_callback(const yolo_msgs::msg::DetectionArray::SharedPtr msg);
  void class_filter_callback(const std_msgs::msg::String::SharedPtr msg);

private:
  std::string class_to_filter_;

  rclcpp::Subscription<yolo_msgs::msg::DetectionArray>::SharedPtr detections_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr class_filter_sub_;
  rclcpp::Publisher<yolo_msgs::msg::DetectionArray>::SharedPtr filtered_detections_pub_;
};

ClassFilterNode::ClassFilterNode() : Node("class_filter_node")
{
  rclcpp::QoS qos_profile(10);

  detections_sub_ = create_subscription<yolo_msgs::msg::DetectionArray>(
      "detections", qos_profile, std::bind(&ClassFilterNode::detections_callback, this, _1));

  class_filter_sub_ = create_subscription<std_msgs::msg::String>(
      "class_filter", qos_profile, std::bind(&ClassFilterNode::class_filter_callback, this, _1));

  filtered_detections_pub_ = create_publisher<yolo_msgs::msg::DetectionArray>("filtered/detections", qos_profile);

  RCLCPP_INFO(get_logger(), "ClassFilterNode started. Waiting for class filter on 'class_filter' topic.");
}

void ClassFilterNode::class_filter_callback(const std_msgs::msg::String::SharedPtr msg)
{
  if (class_to_filter_ != msg->data)
  {
    RCLCPP_INFO(get_logger(), "Class filter updated: '%s' -> '%s'", class_to_filter_.c_str(), msg->data.c_str());
    class_to_filter_ = msg->data;
  }
}

void ClassFilterNode::detections_callback(const yolo_msgs::msg::DetectionArray::SharedPtr msg)
{
  yolo_msgs::msg::DetectionArray filtered_msg = *msg;

  filtered_msg.detections.erase(std::remove_if(filtered_msg.detections.begin(), filtered_msg.detections.end(),
                                               [this](const yolo_msgs::msg::Detection& detection) {
                                                 return detection.class_name != class_to_filter_;
                                               }),
                                filtered_msg.detections.end());

  filtered_detections_pub_->publish(filtered_msg);
}

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<ClassFilterNode>();
  auto executor = std::make_unique<rclcpp::executors::StaticSingleThreadedExecutor>();
  executor->add_node(node);
  executor->spin();

  rclcpp::shutdown();
  return 0;
}