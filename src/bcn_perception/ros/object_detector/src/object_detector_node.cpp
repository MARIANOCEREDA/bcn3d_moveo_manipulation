#include "bcn_perception/object_detector/object_detector_node.hpp"

#include <cmath>
#include <exception>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp_components/register_node_macro.hpp"

namespace bcn_perception
{

    ObjectDetectorNode::ObjectDetectorNode(const rclcpp::NodeOptions & options)
    : rclcpp_lifecycle::LifecycleNode(
          "object_detector", rclcpp::NodeOptions(options).use_intra_process_comms(true))
    {
        declare_parameter<std::string>("depth_topic", "/depth_image/workspace");
        declare_parameter<std::string>("camera_info_topic", "/camera/camera_info");
        declare_parameter<std::string>("detections_topic", "/objects/detections");
        declare_parameter<std::string>("target_frame", "world");
        declare_parameter<double>("exclusion_radius", 0.0);
        declare_parameter<bool>("display_latency", false);
        object_localizer_ = std::make_shared<object_localizer::ObjectLocalizer>();
    }

    ObjectDetectorNode::CallbackReturn ObjectDetectorNode::on_configure(const rclcpp_lifecycle::State &)
    {
        depth_topic_ = get_parameter("depth_topic").as_string();
        camera_info_topic_ = get_parameter("camera_info_topic").as_string();
        detections_topic_ = get_parameter("detections_topic").as_string();
        target_frame_ = get_parameter("target_frame").as_string();
        exclusion_radius_ = get_parameter("exclusion_radius").as_double();
        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
        detections_pub_ = create_publisher<vision_msgs::msg::Detection3DArray>(detections_topic_, 5);
        display_latency_ = get_parameter("display_latency").as_bool();
        RCLCPP_INFO(
            get_logger(), "Configured: %s, %s -> %s (boxes in %s)", depth_topic_.c_str(),
            camera_info_topic_.c_str(), detections_topic_.c_str(), target_frame_.c_str());
        return CallbackReturn::SUCCESS;
    }

    ObjectDetectorNode::CallbackReturn ObjectDetectorNode::on_activate(const rclcpp_lifecycle::State &)
    {
        detections_pub_->on_activate();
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
        detections_pub_->on_deactivate();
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
        try {
            StereoCameraInfo info = stereo_camera_info_;
            info.left.from_camera_info_msg(*msg);
            // Gazebo's rgbd_camera has no right camera: placeholder until a real stereo calibration.
            info.right = info.left;
            info.optical_frame = msg->header.frame_id;
            if (!update_optical_to_target(info.optical_frame, info)) {
                return;
            }
            info.validate();
            object_localizer_->set_camera_info(info);
            stereo_camera_info_ = std::move(info);
            camera_info_ = std::move(msg);
        } catch (const std::exception & e) {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 5000, "Invalid camera info on %s: %s", camera_info_topic_.c_str(),
                e.what());
        }
    }

    void ObjectDetectorNode::depth_callback(sensor_msgs::msg::Image::UniquePtr msg)
    {
        if (!camera_info_) {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 5000, "No camera info yet, skipping depth image");
            return;
        }
        const auto start_t = std::chrono::steady_clock::now();
        auto depth_scale = depth_scale_from_encoding(msg->encoding);
        if (depth_scale <= 0.0) {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 5000, "Unsupported depth encoding '%s', skipping depth image",
                msg->encoding.c_str());
            return;
        }
        stereo_camera_info_.depth_scale = depth_scale;
        // 1. Create binary mask from depth: 1 for objects, 0 for background and the table.
        int cv_type = from_encoding_to_cv_type(msg->encoding);

        if (cv_type == 0) {
            RCLCPP_ERROR(get_logger(), "Invalid image encoding %s", msg->encoding.c_str());
            return;
        }

        const cv::Mat depth(
            static_cast<int>(msg->height), static_cast<int>(msg->width), cv_type,
            const_cast<uint8_t *>(msg->data.data()), msg->step);

        cv::Mat mask = (depth > 0);

        std::vector<Cluster> objects;

        // 2. Call the objects localizer
        try {
            object_localizer_->locate_objects(depth, mask, objects);
        } catch (const std::exception & e) {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 5000, "Object localization failed: %s", e.what());
            return;
        }

        if (display_latency_) {
            const std::chrono::duration<double, std::milli> elapsed_time =
                std::chrono::steady_clock::now() - start_t;
            RCLCPP_INFO_THROTTLE(
                get_logger(), *get_clock(), 5000, "Execution time for depth_callback in object_detector: %.2f ms",
                elapsed_time.count());
        }

        // 3. Publish an array of detected objects.
        std_msgs::msg::Header header = msg->header;
        header.frame_id = target_frame_;
        auto detections = to_detections_msg(objects, header);
        detections_pub_->publish(std::move(detections));
    }

    void ObjectDetectorNode::release_resources()
    {
        depth_sub_.reset();
        camera_info_sub_.reset();
        detections_pub_.reset();
        camera_info_.reset();
        tf_listener_.reset();
        tf_buffer_.reset();
    }

    bool ObjectDetectorNode::update_optical_to_target(
        const std::string & optical_frame, StereoCameraInfo & info)
    {
        geometry_msgs::msg::TransformStamped tf;
        try {
            tf = tf_buffer_->lookupTransform(target_frame_, optical_frame, tf2::TimePointZero);
        } catch (const tf2::TransformException & e) {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 5000, "No transform %s -> %s yet: %s", optical_frame.c_str(),
                target_frame_.c_str(), e.what());
            return false;
        }
        const auto & t = tf.transform.translation;
        const auto & q = tf.transform.rotation;
        info.optical_to_base = CameraExtrinsics::from_quaternion(
            target_frame_, optical_frame, Point3{t.x, t.y, t.z}, q.x, q.y, q.z, q.w);
        return true;
    }

    double ObjectDetectorNode::depth_scale_from_encoding(const std::string & encoding)
    {
        double scale = 0.0;
        if (encoding == sensor_msgs::image_encodings::TYPE_32FC1) {
            scale = 1.0;
        }
        if (encoding == sensor_msgs::image_encodings::TYPE_16UC1) {
            scale = 0.001;
        }
        return scale;
    }

    int ObjectDetectorNode::from_encoding_to_cv_type(const std::string & encoding)
    {
        int cv_type = 0;
        if (encoding == sensor_msgs::image_encodings::TYPE_16UC1) {
            cv_type = CV_16UC1; // usually depth in mm
        } else if (encoding == sensor_msgs::image_encodings::TYPE_32FC1) {
            cv_type = CV_32FC1; // usually depth in m
        }
        return cv_type;
    }

    vision_msgs::msg::Detection3DArray::UniquePtr ObjectDetectorNode::to_detections_msg(
        const std::vector<Cluster> & clusters, const std_msgs::msg::Header & header) const
    {
        auto detections = std::make_unique<vision_msgs::msg::Detection3DArray>();
        detections->header = header;
        detections->detections.reserve(clusters.size());
        for (const auto & cluster : clusters) {
            if (std::hypot(cluster.pose.x, cluster.pose.y) < exclusion_radius_) {
                continue;
            }
            vision_msgs::msg::Detection3D detection;
            detection.header = header;
            detection.id = std::to_string(detections->detections.size());
            detection.bbox.center.position.x = cluster.pose.x;
            detection.bbox.center.position.y = cluster.pose.y;
            detection.bbox.center.position.z = cluster.pose.z;
            detection.bbox.center.orientation.w = 1.0;
            detection.bbox.size.x = cluster.size.x;
            detection.bbox.size.y = cluster.size.y;
            detection.bbox.size.z = cluster.size.z;

            vision_msgs::msg::ObjectHypothesisWithPose hypothesis;
            hypothesis.hypothesis.class_id = "object";
            hypothesis.hypothesis.score = 1.0;
            hypothesis.pose.pose = detection.bbox.center;
            detection.results.push_back(std::move(hypothesis));

            detections->detections.push_back(std::move(detection));
        }
        return detections;
    }

} // namespace bcn_perception

RCLCPP_COMPONENTS_REGISTER_NODE(bcn_perception::ObjectDetectorNode)
