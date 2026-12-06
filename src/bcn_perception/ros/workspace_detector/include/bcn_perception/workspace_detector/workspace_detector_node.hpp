#pragma once

#include <memory>
#include <string>

#include "bcn_perception/depth_image_filter/depth_image_filter.hpp"
#include "bcn_perception/pcl_passthrough_filter/pcl_passthrough_filter.hpp"
#include "bcn_perception/plane_limits_finder/plane_limits_finder.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace bcn_perception
{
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
            void cloud_callback(sensor_msgs::msg::PointCloud2::UniquePtr msg);
            void depth_callback(sensor_msgs::msg::Image::UniquePtr msg);
            void camera_info_callback(sensor_msgs::msg::CameraInfo::ConstSharedPtr msg);
            void find_workspace(const pcl::PointCloud<pcl::PointXYZ>::ConstPtr & cloud, const std::string & frame_id);
            void release_resources();

            /**
             * @brief Gives depth_filter_ the camera model, from the camera info and TF.
             * @param depth_frame Frame of the depth image (optical).
             * @return False, with a throttled warning, if the camera info or the transform is missing.
             */
            bool init_depth_camera(const std::string & depth_frame);

            static pcl::PointCloud<pcl::PointXYZ>::Ptr to_pcl(const sensor_msgs::msg::PointCloud2 & msg);
            static sensor_msgs::msg::PointCloud2::UniquePtr to_msg(
                const pcl::PointCloud<pcl::PointXYZ> & cloud, const std_msgs::msg::Header & header);

            /**
             * @brief Wraps the image data without copying.
             * @throws std::invalid_argument if the encoding is not 32FC1 or 16UC1.
             */
            static cv::Mat to_cv(sensor_msgs::msg::Image & msg);

            std::string input_topic_;
            std::string output_topic_;
            std::string depth_input_topic_;
            std::string depth_output_topic_;
            std::string camera_info_topic_;
            bool display_latency_{false};
            bool workspace_found_{false};
            std::string limits_frame_; ///< Frame of the workspace limits: the cloud's frame.

            std::unique_ptr<pcl_passthrough_filter::PCLPassthroughFilter> filter_;
            std::unique_ptr<plane_limits_finder::PlaneLimitsFinder> plane_limits_finder_;
            std::unique_ptr<depth_image_filter::DepthImageFilter> depth_filter_;
            sensor_msgs::msg::CameraInfo::ConstSharedPtr camera_info_; ///< Latest; null until received.

            std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
            std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

            rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
            rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
            rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
            rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
            rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::Image>::SharedPtr depth_pub_;
    };
} // namespace bcn_perception
