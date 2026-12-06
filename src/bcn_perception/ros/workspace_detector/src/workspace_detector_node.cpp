#include "bcn_perception/workspace_detector/workspace_detector_node.hpp"

#include <chrono>
#include <functional>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include "rclcpp_components/register_node_macro.hpp"
#include "sensor_msgs/image_encodings.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/exceptions.hpp"

namespace bcn_perception
{

    WorkspaceDetectorNode::WorkspaceDetectorNode(const rclcpp::NodeOptions &options)
        : rclcpp_lifecycle::LifecycleNode(
              "workspace_detector", rclcpp::NodeOptions(options).use_intra_process_comms(true))
    {
        declare_parameter<std::string>("input_topic", "/camera/points");
        declare_parameter<std::string>("output_topic", "/points/workspace");
        declare_parameter<std::string>("depth_input_topic", "/camera/depth_image");
        declare_parameter<std::string>("depth_output_topic", "/depth_image/workspace");
        declare_parameter<std::string>("camera_info_topic", "/camera/camera_info");
        declare_parameter<bool>("display_latency", false);
    }

    WorkspaceDetectorNode::CallbackReturn WorkspaceDetectorNode::on_configure(
        const rclcpp_lifecycle::State &)
    {
        input_topic_ = get_parameter("input_topic").as_string();
        output_topic_ = get_parameter("output_topic").as_string();
        depth_input_topic_ = get_parameter("depth_input_topic").as_string();
        depth_output_topic_ = get_parameter("depth_output_topic").as_string();
        camera_info_topic_ = get_parameter("camera_info_topic").as_string();
        display_latency_ = get_parameter("display_latency").as_bool();
        workspace_found_ = false;
        plane_limits_finder_ = std::make_unique<plane_limits_finder::PlaneLimitsFinder>();
        filter_ = std::make_unique<pcl_passthrough_filter::PCLPassthroughFilter>();
        depth_filter_ = std::make_unique<depth_image_filter::DepthImageFilter>();
        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, this);
        cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_topic_, 5);
        depth_pub_ = create_publisher<sensor_msgs::msg::Image>(depth_output_topic_, 5);
        RCLCPP_INFO(
            get_logger(), "Configured: %s -> %s, %s -> %s", input_topic_.c_str(), output_topic_.c_str(),
            depth_input_topic_.c_str(), depth_output_topic_.c_str());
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
        cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
            input_topic_, rclcpp::SensorDataQoS().reliable(),
            std::bind(&WorkspaceDetectorNode::cloud_callback, this, std::placeholders::_1));
        depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
            depth_input_topic_, rclcpp::SensorDataQoS().reliable(),
            std::bind(&WorkspaceDetectorNode::depth_callback, this, std::placeholders::_1));
        return CallbackReturn::SUCCESS;
    }

    WorkspaceDetectorNode::CallbackReturn WorkspaceDetectorNode::on_deactivate(
        const rclcpp_lifecycle::State &)
    {
        cloud_sub_.reset();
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

    void WorkspaceDetectorNode::cloud_callback(sensor_msgs::msg::PointCloud2::UniquePtr msg)
    {
        if (!filter_ || !plane_limits_finder_ || !cloud_pub_ || !cloud_pub_->is_activated())
        {
            return;
        }
        const auto start_t = std::chrono::steady_clock::now();
        const auto cloud = to_pcl(*msg);
        if (!workspace_found_)
        {
            auto region_of_interest = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
            filter_->filter(cloud, *region_of_interest);
            find_workspace(region_of_interest, msg->header.frame_id);
        }
        pcl::PointCloud<pcl::PointXYZ> filtered_cloud;
        filter_->filter(cloud, filtered_cloud);
        auto out_msg = to_msg(filtered_cloud, msg->header);
        cloud_pub_->publish(std::move(out_msg));
        if (display_latency_)
        {
            const std::chrono::duration<double, std::milli> elapsed_time =
                std::chrono::steady_clock::now() - start_t;
            RCLCPP_INFO_THROTTLE(
                get_logger(), *get_clock(), 5000,
                "Execution time for cloud_callback: %.2f ms", elapsed_time.count());
        }
    }

    void WorkspaceDetectorNode::depth_callback(sensor_msgs::msg::Image::UniquePtr msg)
    {
        if (!depth_filter_ || !depth_pub_ || !depth_pub_->is_activated())
        {
            return;
        }
        if (workspace_found_)
        {
            if (!depth_filter_->has_camera() && !init_depth_camera(msg->header.frame_id))
            {
                return;
            }
            try
            {
                cv::Mat depth = to_cv(*msg);
                depth_filter_->filter(depth);
            }
            catch (const std::exception &e)
            {
                RCLCPP_WARN_THROTTLE(
                    get_logger(), *get_clock(), 5000, "Dropping depth image: %s", e.what());
                return;
            }
        }
        depth_pub_->publish(std::move(msg));
    }

    void WorkspaceDetectorNode::camera_info_callback(sensor_msgs::msg::CameraInfo::ConstSharedPtr msg)
    {
        camera_info_ = std::move(msg);
    }

    bool WorkspaceDetectorNode::init_depth_camera(const std::string &depth_frame)
    {
        if (!camera_info_)
        {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 5000, "No camera info on %s yet", camera_info_topic_.c_str());
            return false;
        }
        try
        {
            const auto tf = tf_buffer_->lookupTransform(limits_frame_, depth_frame, tf2::TimePointZero);
            const auto &t = tf.transform.translation;
            const auto &q = tf.transform.rotation;
            CameraIntrinsics intrinsics;
            intrinsics.from_camera_info_msg(*camera_info_);
            depth_filter_->set_camera(
                intrinsics,
                CameraExtrinsics::from_quaternion(limits_frame_, depth_frame, {t.x, t.y, t.z}, q.x, q.y, q.z, q.w));
        }
        catch (const std::exception &e)
        {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 5000, "Depth camera model not ready: %s", e.what());
            return false;
        }
        RCLCPP_INFO(get_logger(), "Depth image filtered in %s", limits_frame_.c_str());
        return true;
    }

    void WorkspaceDetectorNode::find_workspace(
        const pcl::PointCloud<pcl::PointXYZ>::ConstPtr &cloud, const std::string &frame_id)
    {
        try
        {
            AxisLimitsPcl plane_limits;
            plane_limits_finder_->workspace_from_pcl(cloud, plane_limits);
            plane_limits.z_limits.max = std::numeric_limits<double>::infinity();
            filter_->set_limits(
                {plane_limits.x_limits.min, plane_limits.x_limits.max},
                {plane_limits.y_limits.min, plane_limits.y_limits.max},
                {plane_limits.z_limits.min, plane_limits.z_limits.max});
            depth_filter_->set_limits(plane_limits);
            limits_frame_ = frame_id;
            workspace_found_ = true;
            RCLCPP_INFO(
                get_logger(), "Workspace found in %s: x [%.3f, %.3f], y [%.3f, %.3f], z [%.3f, inf]",
                frame_id.c_str(), plane_limits.x_limits.min, plane_limits.x_limits.max,
                plane_limits.y_limits.min, plane_limits.y_limits.max, plane_limits.z_limits.min);
        }
        catch (const std::exception &e)
        {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 5000,
                "Workspace not found yet, keeping the configured limits: %s", e.what());
        }
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr WorkspaceDetectorNode::to_pcl(
        const sensor_msgs::msg::PointCloud2 &msg)
    {
        auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
        cloud->reserve(static_cast<std::size_t>(msg.width) * msg.height);
        sensor_msgs::PointCloud2ConstIterator<float> iter_x(msg, "x");
        sensor_msgs::PointCloud2ConstIterator<float> iter_y(msg, "y");
        sensor_msgs::PointCloud2ConstIterator<float> iter_z(msg, "z");
        for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z)
        {
            cloud->push_back(pcl::PointXYZ(*iter_x, *iter_y, *iter_z));
        }
        cloud->is_dense = msg.is_dense;
        return cloud;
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
        cloud_sub_.reset();
        depth_sub_.reset();
        camera_info_sub_.reset();
        cloud_pub_.reset();
        depth_pub_.reset();
        tf_listener_.reset();
        tf_buffer_.reset();
        filter_.reset();
        plane_limits_finder_.reset();
        depth_filter_.reset();
        camera_info_.reset();
        limits_frame_.clear();
        workspace_found_ = false;
    }

} // namespace bcn_perception

RCLCPP_COMPONENTS_REGISTER_NODE(bcn_perception::WorkspaceDetectorNode)
