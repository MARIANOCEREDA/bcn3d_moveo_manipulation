#pragma once

#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace pcl_frame_relay
{

    /**
     * Re-stamp a PointCloud2 with a different frame_id and republish it unchanged.
     *
     * Gazebo's rgbd_camera computes its point cloud in the sensor link convention
     * (+X forward, +Y left, +Z up), but stamps it with the sensor's gz_frame_id,
     * which is the optical frame (+Z forward) so that the images are correct.
     * This node gives the cloud the link-convention frame instead.
     *
     * ros2 run bcn_gazebo pcl_frame_relay --ros-args -p frame_id:=camera_left_camera_frame \
     *     -r points_in:=/camera/points_raw -r points_out:=/camera/points
     */
    class PCLFrameRelay : public rclcpp::Node
    {
        public:
            explicit PCLFrameRelay(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

        private:
            void relay(sensor_msgs::msg::PointCloud2::UniquePtr msg);

            std::string frame_id_;
            rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pcl_sub_;
            rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pcl_pub_;
    };

} // namespace pcl_frame_relay
