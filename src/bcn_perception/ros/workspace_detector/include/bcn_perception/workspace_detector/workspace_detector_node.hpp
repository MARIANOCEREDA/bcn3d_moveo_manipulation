#pragma once

#include <memory>
#include <string>

#include "bcn_perception/plane_limits_finder/plane_limits_finder.hpp"
#include "bcn_perception/workspace_segmenter/workspace_segmenter.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace bcn_perception
{
    /**
     * @brief Keeps only the objects standing on the workspace plane in the depth image.
     * @details Finds the plane closest to the camera once, from the backprojected depth image, then
     * sets every pixel that is not above it (the plane, anything off it, holes) to 0. Depth images
     * are not published until the plane is found. Works in the depth image's optical frame, no TF.
     * The plane search ignores pixels deeper than max_workspace_depth, so the far floor doesn't compete.
     * @par Usage
     * `ros2 run bcn_perception workspace_detector_node --ros-args
     *  -p depth_input_topic:=/camera/depth_image -p depth_output_topic:=/depth_image/workspace
     *  -p camera_info_topic:=/camera/camera_info -p output_topic:=/points/workspace`,
     * then `ros2 lifecycle set /workspace_detector configure` and `activate`.
     */
    class WorkspaceDetectorNode : public rclcpp_lifecycle::LifecycleNode
    {
        public:
            using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

            explicit WorkspaceDetectorNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

            CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
            CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
            CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
            CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
            CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous_state) override;
            CallbackReturn on_error(const rclcpp_lifecycle::State & previous_state) override;

        private:
            void depth_callback(sensor_msgs::msg::Image::UniquePtr msg);
            void camera_info_callback(sensor_msgs::msg::CameraInfo::ConstSharedPtr msg);
            void release_resources();

            /**
             * @brief Gives segmenter_ the intrinsics from the latest camera info.
             * @return False, with a throttled warning, if there is no valid camera info yet.
             */
            bool init_camera();

            /**
             * @brief Backprojects the depth image and looks for the workspace plane in it.
             * @return False, with a throttled warning, if no plane was found.
             */
            bool find_workspace(const cv::Mat & depth);

            static sensor_msgs::msg::PointCloud2::UniquePtr to_msg(
                const pcl::PointCloud<pcl::PointXYZ> & cloud, const std_msgs::msg::Header & header);

            /**
             * @brief Wraps the image data without copying.
             * @throws std::invalid_argument if the encoding is not 32FC1 or 16UC1.
             */
            static cv::Mat to_cv(sensor_msgs::msg::Image & msg);

            std::string output_topic_;
            std::string depth_input_topic_;
            std::string depth_output_topic_;
            std::string camera_info_topic_;
            bool display_latency_{false};
            float max_workspace_depth_{2.0F}; ///< Plane search ignores deeper pixels [m].

            std::unique_ptr<plane_limits_finder::PlaneLimitsFinder> plane_limits_finder_;
            std::unique_ptr<workspace_segmenter::WorkspaceSegmenter> segmenter_;
            sensor_msgs::msg::CameraInfo::ConstSharedPtr camera_info_; ///< Latest; null until received.

            rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
            rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
            rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
            rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::Image>::SharedPtr depth_pub_;
    };
} // namespace bcn_perception
