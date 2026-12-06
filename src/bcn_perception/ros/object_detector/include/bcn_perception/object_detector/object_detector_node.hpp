#pragma once

#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace bcn_perception
{
    /**
     * @brief Detects objects in the filtered depth image.
     * @details Lifecycle node: subscribes on activate. Intra-process comms are forced on, so the depth
     * image is not copied when composed in the same container as its publisher.
     * @par Usage
     * `ros2 run bcn_perception object_detector_node --ros-args
     *  -p depth_topic:=/depth_image/workspace -p camera_info_topic:=/camera/camera_info`,
     * then `ros2 lifecycle set /object_detector configure` and `activate`.
     */
    class ObjectDetectorNode : public rclcpp_lifecycle::LifecycleNode
    {
        public:
            using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

            explicit ObjectDetectorNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

            CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
            CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
            CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
            CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
            CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous_state) override;
            CallbackReturn on_error(const rclcpp_lifecycle::State & previous_state) override;

        private:
            void camera_info_callback(sensor_msgs::msg::CameraInfo::ConstSharedPtr msg);
            void depth_callback(sensor_msgs::msg::Image::UniquePtr msg);
            void release_resources();

            std::string depth_topic_;
            std::string camera_info_topic_;

            sensor_msgs::msg::CameraInfo::ConstSharedPtr camera_info_; ///< Latest; null until received.

            rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
            rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
    };
} // namespace bcn_perception
