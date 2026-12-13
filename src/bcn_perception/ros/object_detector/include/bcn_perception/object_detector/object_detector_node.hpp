#pragma once

#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "bcn_perception/object_localizer/object_localizer.hpp"
#include "bcn_perception/common/camera_utils.hpp"
#include "sensor_msgs/image_encodings.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "vision_msgs/msg/detection3_d_array.hpp"

namespace bcn_perception
{
    /**
     * @brief Detects the objects in the workspace depth image and publishes them as 3D boxes in
     * target_frame.
     * @details The camera's pose in target_frame comes from TF; depth images are skipped until it is
     * known. Intra-process comms are forced on, so the depth image is not copied when composed in
     * the same container as its publisher. With `exclusion_radius` > 0, boxes centred that close to
     * target_frame's z axis are dropped: with target_frame at the robot base, that is the robot itself.
     * @par Usage
     * `ros2 run bcn_perception object_detector_node --ros-args -p depth_topic:=/depth_image/workspace
     *  -p camera_info_topic:=/camera/camera_info -p detections_topic:=/objects/detections`,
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

            /**
             * @brief Metres per depth unit for a depth-image encoding.
             * @return 1.0 for 32FC1 [m], 0.001 for 16UC1 [mm], 0 for any other encoding.
             */
            static double depth_scale_from_encoding(const std::string & encoding);

            static int from_encoding_to_cv_type(const std::string & encoding);

            /**
             * @brief Clusters to a Detection3DArray, one detection per cluster outside `exclusion_radius_`, in input
             * order; ids are renumbered 0, 1, ...
             * @details bbox is the cluster's axis-aligned 3D box (centre and size). results[0] repeats the
             * centre, with class_id "object" and score 1. The pixel box has no field in Detection3D and is
             * dropped.
             * @param header Header of the depth image with frame_id set to target_frame, the boxes' frame.
             */
            vision_msgs::msg::Detection3DArray::UniquePtr to_detections_msg(
                const std::vector<Cluster> & clusters, const std_msgs::msg::Header & header) const;

        private:
            void camera_info_callback(sensor_msgs::msg::CameraInfo::ConstSharedPtr msg);
            void depth_callback(sensor_msgs::msg::Image::UniquePtr msg);
            void release_resources();

            /**
             * @brief Looks up optical_frame in target_frame_ (latest available, no wait).
             * @return false, with a throttled warning, if TF has no such transform yet.
             */
            bool update_optical_to_target(const std::string & optical_frame, StereoCameraInfo & info);

            std::string depth_topic_;
            std::string camera_info_topic_;
            std::string detections_topic_;
            std::string target_frame_; ///< Frame of the published boxes.
            /// Boxes centred closer than this to target_frame's z axis are dropped (the robot's own base) [m]; 0 = off.
            double exclusion_radius_{0.0};

            sensor_msgs::msg::CameraInfo::ConstSharedPtr camera_info_; ///< Latest; null until received.

            rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
            rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;

            rclcpp_lifecycle::LifecyclePublisher<vision_msgs::msg::Detection3DArray>::SharedPtr detections_pub_;

            std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
            std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

            std::shared_ptr<object_localizer::ObjectLocalizer> object_localizer_;
            StereoCameraInfo stereo_camera_info_;

            bool display_latency_{false};
    };
} // namespace bcn_perception
