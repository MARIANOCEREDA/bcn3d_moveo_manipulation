#include "bcn_perception/workspace_detector/workspace_detector_node.hpp"

#include <chrono>
#include <functional>
#include <stdexcept>
#include <utility>
#include <vector>

#include "rclcpp_components/register_node_macro.hpp"
#include "sensor_msgs/image_encodings.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

namespace bcn_perception
{

    WorkspaceDetectorNode::WorkspaceDetectorNode(const rclcpp::NodeOptions &options)
        : rclcpp_lifecycle::LifecycleNode(
              "workspace_detector", rclcpp::NodeOptions(options).use_intra_process_comms(true))
    {
        declare_parameter<std::string>("output_topic", "/points/workspace");
        declare_parameter<std::string>("depth_input_topic", "/camera/depth_image");
        declare_parameter<std::string>("depth_output_topic", "/depth_image/workspace");
        declare_parameter<std::string>("camera_info_topic", "/camera/camera_info");
        declare_parameter<double>("max_workspace_depth", 2.0);
        declare_parameter<double>("min_object_height", 0.015);
        declare_parameter<double>("max_object_height", 0.5);
        declare_parameter<bool>("display_latency", false);
    }

    WorkspaceDetectorNode::CallbackReturn WorkspaceDetectorNode::on_configure(
        const rclcpp_lifecycle::State &)
    {
        output_topic_ = get_parameter("output_topic").as_string();
        depth_input_topic_ = get_parameter("depth_input_topic").as_string();
        depth_output_topic_ = get_parameter("depth_output_topic").as_string();
        camera_info_topic_ = get_parameter("camera_info_topic").as_string();
        display_latency_ = get_parameter("display_latency").as_bool();
        max_workspace_depth_ = static_cast<float>(get_parameter("max_workspace_depth").as_double());
        plane_limits_finder_ = std::make_unique<plane_limits_finder::PlaneLimitsFinder>();
        segmenter_ = std::make_unique<workspace_segmenter::WorkspaceSegmenter>();
        try
        {
            segmenter_->set_height_limits(
                get_parameter("min_object_height").as_double(), get_parameter("max_object_height").as_double());
        }
        catch (const std::invalid_argument &e)
        {
            RCLCPP_ERROR(get_logger(), "Invalid object height parameters: %s", e.what());
            release_resources();
            return CallbackReturn::FAILURE;
        }
        cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_topic_, 5);
        depth_pub_ = create_publisher<sensor_msgs::msg::Image>(depth_output_topic_, 5);
        RCLCPP_INFO(
            get_logger(), "Configured: %s -> %s, %s", depth_input_topic_.c_str(), depth_output_topic_.c_str(),
            output_topic_.c_str());
        return CallbackReturn::SUCCESS;
    }

    WorkspaceDetectorNode::CallbackReturn WorkspaceDetectorNode::on_activate(
        const rclcpp_lifecycle::State &)
    {
        cloud_pub_->on_activate();
        depth_pub_->on_activate();
        camera_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
            camera_info_topic_, rclcpp::SensorDataQoS().reliable(),
            std::bind(&WorkspaceDetectorNode::camera_info_callback, this, std::placeholders::_1));
        depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
            depth_input_topic_, rclcpp::SensorDataQoS().reliable(),
            std::bind(&WorkspaceDetectorNode::depth_callback, this, std::placeholders::_1));
        return CallbackReturn::SUCCESS;
    }

    WorkspaceDetectorNode::CallbackReturn WorkspaceDetectorNode::on_deactivate(
        const rclcpp_lifecycle::State &)
    {
        depth_sub_.reset();
        camera_info_sub_.reset();
        cloud_pub_->on_deactivate();
        depth_pub_->on_deactivate();
        return CallbackReturn::SUCCESS;
    }

    WorkspaceDetectorNode::CallbackReturn WorkspaceDetectorNode::on_cleanup(
        const rclcpp_lifecycle::State &)
    {
        release_resources();
        return CallbackReturn::SUCCESS;
    }

    WorkspaceDetectorNode::CallbackReturn WorkspaceDetectorNode::on_shutdown(
        const rclcpp_lifecycle::State &)
    {
        release_resources();
        return CallbackReturn::SUCCESS;
    }

    WorkspaceDetectorNode::CallbackReturn WorkspaceDetectorNode::on_error(
        const rclcpp_lifecycle::State &)
    {
        release_resources();
        return CallbackReturn::SUCCESS;
    }

    void WorkspaceDetectorNode::depth_callback(sensor_msgs::msg::Image::UniquePtr msg)
    {
        if (!segmenter_ || !depth_pub_ || !depth_pub_->is_activated())
        {
            return;
        }
        if (!segmenter_->has_camera() && !init_camera())
        {
            return;
        }
        const auto start_t = std::chrono::steady_clock::now();
        auto objects = std::make_unique<pcl::PointCloud<pcl::PointXYZ>>();
        try
        {
            cv::Mat depth = to_cv(*msg);
            if (!segmenter_->has_workspace() && !find_workspace(depth))
            {
                return;
            }
            segmenter_->segment(depth, objects.get());
        }
        catch (const std::exception &e)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Dropping depth image: %s", e.what());
            return;
        }
        cloud_pub_->publish(to_msg(*objects, msg->header));
        depth_pub_->publish(std::move(msg));
        if (display_latency_)
        {
            const std::chrono::duration<double, std::milli> elapsed_time =
                std::chrono::steady_clock::now() - start_t;
            RCLCPP_INFO_THROTTLE(
                get_logger(), *get_clock(), 5000, "Execution time for depth_callback: %.2f ms",
                elapsed_time.count());
        }
    }

    void WorkspaceDetectorNode::camera_info_callback(sensor_msgs::msg::CameraInfo::ConstSharedPtr msg)
    {
        camera_info_ = std::move(msg);
    }

    bool WorkspaceDetectorNode::init_camera()
    {
        if (!camera_info_)
        {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 5000, "No camera info on %s yet", camera_info_topic_.c_str());
            return false;
        }
        try
        {
            CameraIntrinsics intrinsics;
            intrinsics.from_camera_info_msg(*camera_info_);
            segmenter_->set_camera(intrinsics);
        }
        catch (const std::exception &e)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Invalid camera info: %s", e.what());
            return false;
        }
        return true;
    }

    bool WorkspaceDetectorNode::find_workspace(const cv::Mat &depth)
    {
        try
        {
            auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
            segmenter_->to_cloud(depth, *cloud, max_workspace_depth_);
            Eigen::Vector4f plane;
            pcl::Indices inliers;
            plane_limits_finder_->find_plane(cloud, plane, inliers);
            segmenter_->set_workspace(plane, *cloud, inliers);
            RCLCPP_INFO(
                get_logger(), "Workspace found: plane %.3f x + %.3f y + %.3f z + %.3f = 0, %zu inliers",
                plane[0], plane[1], plane[2], plane[3], inliers.size());
        }
        catch (const std::exception &e)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Workspace not found yet: %s", e.what());
            return false;
        }
        return true;
    }

    sensor_msgs::msg::PointCloud2::UniquePtr WorkspaceDetectorNode::to_msg(
        const pcl::PointCloud<pcl::PointXYZ> &cloud, const std_msgs::msg::Header &header)
    {
        auto msg = std::make_unique<sensor_msgs::msg::PointCloud2>();
        msg->header = header;
        sensor_msgs::PointCloud2Modifier modifier(*msg);
        modifier.setPointCloud2FieldsByString(1, "xyz");
        modifier.resize(cloud.size());
        msg->is_dense = true;
        sensor_msgs::PointCloud2Iterator<float> iter_x(*msg, "x");
        sensor_msgs::PointCloud2Iterator<float> iter_y(*msg, "y");
        sensor_msgs::PointCloud2Iterator<float> iter_z(*msg, "z");
        for (const auto &point : cloud)
        {
            *iter_x = point.x;
            *iter_y = point.y;
            *iter_z = point.z;
            ++iter_x;
            ++iter_y;
            ++iter_z;
        }
        return msg;
    }

    cv::Mat WorkspaceDetectorNode::to_cv(sensor_msgs::msg::Image &msg)
    {
        namespace enc = sensor_msgs::image_encodings;
        int type = 0;
        if (msg.encoding == enc::TYPE_32FC1)
        {
            type = CV_32FC1;
        }
        else if (msg.encoding == enc::TYPE_16UC1 || msg.encoding == enc::MONO16)
        {
            type = CV_16UC1;
        }
        else
        {
            throw std::invalid_argument("unsupported depth encoding " + msg.encoding);
        }
        return cv::Mat(static_cast<int>(msg.height), static_cast<int>(msg.width), type, msg.data.data(), msg.step);
    }

    void WorkspaceDetectorNode::release_resources()
    {
        depth_sub_.reset();
        camera_info_sub_.reset();
        cloud_pub_.reset();
        depth_pub_.reset();
        plane_limits_finder_.reset();
        segmenter_.reset();
        camera_info_.reset();
    }

} // namespace bcn_perception

RCLCPP_COMPONENTS_REGISTER_NODE(bcn_perception::WorkspaceDetectorNode)
