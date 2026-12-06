#include "bcn_perception/pcl_passthrough_filter/pcl_passthrough_filter.hpp"

namespace bcn_perception
{
    namespace pcl_passthrough_filter
    {
        PCLPassthroughFilter::PCLPassthroughFilter()
        {
            apply_limits();
        }

        void PCLPassthroughFilter::filter(
            const pcl::PointCloud<pcl::PointXYZ>::ConstPtr & cloud,
            pcl::PointCloud<pcl::PointXYZ> & filtered_cloud)
        {
            filtered_cloud.clear();
            const bool is_empty = cloud->empty();
            if (is_empty) {
                return;
            }
            crop_box_.setInputCloud(cloud);
            crop_box_.filter(filtered_cloud);
        }

        void PCLPassthroughFilter::set_limits(
            const std::vector<double> & x_lims, const std::vector<double> & y_lims,
            const std::vector<double> & z_lims)
        {
            PassthroughParams limits;
            limits.x_limits = to_axis_limits("x", x_lims);
            limits.y_limits = to_axis_limits("y", y_lims);
            limits.z_limits = to_axis_limits("z", z_lims);
            limits_ = limits;
            apply_limits();
        }

        void PCLPassthroughFilter::apply_limits()
        {
            crop_box_.setMin(Eigen::Vector4f(
                static_cast<float>(limits_.x_limits.min), static_cast<float>(limits_.y_limits.min),
                static_cast<float>(limits_.z_limits.min), 1.0f));
            crop_box_.setMax(Eigen::Vector4f(
                static_cast<float>(limits_.x_limits.max), static_cast<float>(limits_.y_limits.max),
                static_cast<float>(limits_.z_limits.max), 1.0f));
        }
    } // namespace pcl_passthrough_filter
} // namespace bcn_perception
