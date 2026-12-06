#include "bcn_gazebo/pcl_frame_relay.hpp"

#include <memory>
#include <utility>

namespace pcl_frame_relay
{

    PCLFrameRelay::PCLFrameRelay(const rclcpp::NodeOptions & options)
    : rclcpp::Node("pointcloud_frame_relay", options)
    {
        frame_id_ = declare_parameter<std::string>("frame_id", "camera_left_camera_frame");
        pcl_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("points_out", 5);
        pcl_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
            "points_in", rclcpp::SensorDataQoS().reliable(),
            [this](sensor_msgs::msg::PointCloud2::UniquePtr msg) { relay(std::move(msg)); });
    }

    void PCLFrameRelay::relay(sensor_msgs::msg::PointCloud2::UniquePtr msg)
    {
        if (!rclcpp::ok(get_node_base_interface()->get_context())) {
            return;
        }
        msg->header.frame_id = frame_id_;
        pcl_pub_->publish(std::move(msg));
    }

} // namespace pcl_frame_relay

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<pcl_frame_relay::PCLFrameRelay>());
    rclcpp::shutdown();
    return 0;
}
