#include "bcn_perception/pcl_passthrough_filter/pcl_passtrough_filter_node.hpp"

#include <chrono>
#include <functional>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include "rclcpp_components/register_node_macro.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

namespace bcn_perception
{

    PCLPassthroughFilterNode::PCLPassthroughFilterNode(const rclcpp::NodeOptions &options)
        : rclcpp_lifecycle::LifecycleNode("pcl_passthrough_filter", options)
    {
        const double inf = std::numeric_limits<double>::infinity();
        declare_parameter<std::string>("input_topic", "/camera/points");
        declare_parameter<std::string>("output_topic", "/camera/points_passthrough_filtered");
        declare_parameter<std::vector<double>>("x_limits", {-inf, inf});
        declare_parameter<std::vector<double>>("y_limits", {-inf, inf});
        declare_parameter<std::vector<double>>("z_limits", {-inf, inf});
        declare_parameter<bool>("display_latency", false);
    }

    PCLPassthroughFilterNode::CallbackReturn PCLPassthroughFilterNode::on_configure(
        const rclcpp_lifecycle::State &)
    {
        input_topic_ = get_parameter("input_topic").as_string();
        output_topic_ = get_parameter("output_topic").as_string();
        display_latency_ = get_parameter("display_latency").as_bool();
        const auto x_limits = get_parameter("x_limits").as_double_array();
        const auto y_limits = get_parameter("y_limits").as_double_array();
        const auto z_limits = get_parameter("z_limits").as_double_array();
        try
        {
            filter_ = std::make_unique<pcl_passthrough_filter::PCLPassthroughFilter>(
                x_limits, y_limits, z_limits);
        }
        catch (const std::invalid_argument &e)
        {
            RCLCPP_ERROR(get_logger(), "Invalid filter parameters: %s", e.what());
            return CallbackReturn::FAILURE;
        }
        cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_topic_, 5);
        RCLCPP_INFO(
            get_logger(), "Configured: %s -> %s", input_topic_.c_str(), output_topic_.c_str());
        return CallbackReturn::SUCCESS;
    }

    PCLPassthroughFilterNode::CallbackReturn PCLPassthroughFilterNode::on_activate(
        const rclcpp_lifecycle::State &)
    {
        cloud_pub_->on_activate();
        cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
            input_topic_, rclcpp::SensorDataQoS(),
            std::bind(&PCLPassthroughFilterNode::cloud_callback, this, std::placeholders::_1));
        return CallbackReturn::SUCCESS;
    }

    PCLPassthroughFilterNode::CallbackReturn PCLPassthroughFilterNode::on_deactivate(
        const rclcpp_lifecycle::State &)
    {
        cloud_sub_.reset();
        cloud_pub_->on_deactivate();
        return CallbackReturn::SUCCESS;
    }

    PCLPassthroughFilterNode::CallbackReturn PCLPassthroughFilterNode::on_cleanup(
        const rclcpp_lifecycle::State &)
    {
        release_resources();
        return CallbackReturn::SUCCESS;
    }

    PCLPassthroughFilterNode::CallbackReturn PCLPassthroughFilterNode::on_shutdown(
        const rclcpp_lifecycle::State &)
    {
        release_resources();
        return CallbackReturn::SUCCESS;
    }

    PCLPassthroughFilterNode::CallbackReturn PCLPassthroughFilterNode::on_error(
        const rclcpp_lifecycle::State &)
    {
        release_resources();
        return CallbackReturn::SUCCESS;
    }

    void PCLPassthroughFilterNode::cloud_callback(sensor_msgs::msg::PointCloud2::UniquePtr msg)
    {
        if (!filter_ || !cloud_pub_ || !cloud_pub_->is_activated())
        {
            return;
        }
        const auto start_t = std::chrono::steady_clock::now();
        const auto cloud = to_pcl(*msg);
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

    pcl::PointCloud<pcl::PointXYZ>::Ptr PCLPassthroughFilterNode::to_pcl(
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

    sensor_msgs::msg::PointCloud2::UniquePtr PCLPassthroughFilterNode::to_msg(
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

    void PCLPassthroughFilterNode::release_resources()
    {
        cloud_sub_.reset();
        cloud_pub_.reset();
        filter_.reset();
    }

} // namespace bcn_perception

RCLCPP_COMPONENTS_REGISTER_NODE(bcn_perception::PCLPassthroughFilterNode)
