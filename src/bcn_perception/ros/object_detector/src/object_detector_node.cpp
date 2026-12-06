#include "bcn_perception/object_detector/object_detector_node.hpp"

#include <utility>

#include "rclcpp_components/register_node_macro.hpp"

namespace bcn_perception
{

    ObjectDetectorNode::ObjectDetectorNode(const rclcpp::NodeOptions & options)
    : rclcpp_lifecycle::LifecycleNode(
          "object_detector", rclcpp::NodeOptions(options).use_intra_process_comms(true))
    {
        declare_parameter<std::string>("depth_topic", "/depth_image/workspace");
        declare_parameter<std::string>("camera_info_topic", "/camera/camera_info");
        declare_parameter<bool>("display_latency", false);
    }

    ObjectDetectorNode::CallbackReturn ObjectDetectorNode::on_configure(const rclcpp_lifecycle::State &)
    {
        depth_topic_ = get_parameter("depth_topic").as_string();
        camera_info_topic_ = get_parameter("camera_info_topic").as_string();
        RCLCPP_INFO(get_logger(), "Configured: %s, %s", depth_topic_.c_str(), camera_info_topic_.c_str());
        return CallbackReturn::SUCCESS;
    }

    ObjectDetectorNode::CallbackReturn ObjectDetectorNode::on_activate(const rclcpp_lifecycle::State &)
    {
        camera_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
            camera_info_topic_, rclcpp::SensorDataQoS().reliable(),
            [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
                camera_info_callback(std::move(msg));
            });
        depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
            depth_topic_, rclcpp::SensorDataQoS().reliable(),
            [this](sensor_msgs::msg::Image::UniquePtr msg) { depth_callback(std::move(msg)); });
        return CallbackReturn::SUCCESS;
    }

    ObjectDetectorNode::CallbackReturn ObjectDetectorNode::on_deactivate(const rclcpp_lifecycle::State &)
    {
        depth_sub_.reset();
        camera_info_sub_.reset();
        return CallbackReturn::SUCCESS;
    }

    ObjectDetectorNode::CallbackReturn ObjectDetectorNode::on_cleanup(const rclcpp_lifecycle::State &)
    {
        release_resources();
        return CallbackReturn::SUCCESS;
    }

    ObjectDetectorNode::CallbackReturn ObjectDetectorNode::on_shutdown(const rclcpp_lifecycle::State &)
    {
        release_resources();
        return CallbackReturn::SUCCESS;
    }

    ObjectDetectorNode::CallbackReturn ObjectDetectorNode::on_error(const rclcpp_lifecycle::State &)
    {
        release_resources();
        return CallbackReturn::SUCCESS;
    }

    void ObjectDetectorNode::camera_info_callback(sensor_msgs::msg::CameraInfo::ConstSharedPtr msg)
    {
        camera_info_ = std::move(msg);
    }

    void ObjectDetectorNode::depth_callback(sensor_msgs::msg::Image::UniquePtr msg)
    {
        if (!camera_info_) {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 5000, "No camera info yet, skipping depth image");
            return;
        }
        (void)msg;
    }

    void ObjectDetectorNode::release_resources()
    {
        depth_sub_.reset();
        camera_info_sub_.reset();
        camera_info_.reset();
    }

} // namespace bcn_perception

RCLCPP_COMPONENTS_REGISTER_NODE(bcn_perception::ObjectDetectorNode)
