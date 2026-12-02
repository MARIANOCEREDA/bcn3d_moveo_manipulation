#pragma once

#include <memory>
#include <string>

#include "bcn_perception/pcl_passthrough_filter/pcl_passthrough_filter.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace bcn_perception
{
    class PCLPassthroughFilterNode : public rclcpp_lifecycle::LifecycleNode
    {
        public:
            using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

            explicit PCLPassthroughFilterNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

            CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
            CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
            CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
            CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
            CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous_state) override;
            CallbackReturn on_error(const rclcpp_lifecycle::State & previous_state) override;

        private:
            void cloud_callback(sensor_msgs::msg::PointCloud2::UniquePtr msg);
            void release_resources();

            static pcl::PointCloud<pcl::PointXYZ>::Ptr to_pcl(const sensor_msgs::msg::PointCloud2 & msg);
            static sensor_msgs::msg::PointCloud2::UniquePtr to_msg(
                const pcl::PointCloud<pcl::PointXYZ> & cloud, const std_msgs::msg::Header & header);

            std::string input_topic_;
            std::string output_topic_;
            bool display_latency_{false};
            std::unique_ptr<pcl_passthrough_filter::PCLPassthroughFilter> filter_;
            rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
            rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
    };
} // namespace bcn_perception
