#include "bcn_perception/pcl_passthrough_filter/pcl_passthrough_filter.hpp"

#include <cmath>
#include <stdexcept>

namespace bcn_perception
{
    namespace pcl_passthrough_filter
    {
        PassthroughParams::PassthroughParams(
            const std::vector<double> &x_lims,
            const std::vector<double> &y_lims,
            const std::vector<double> &z_lims)
            : x_limits(to_axis_limits("x", x_lims)),
              y_limits(to_axis_limits("y", y_lims)),
              z_limits(to_axis_limits("z", z_lims))
        {
        }

        AxisLimits PassthroughParams::to_axis_limits(const std::string &axis, const std::vector<double> &lims)
        {
            if (lims.size() != 2)
            {
                throw std::invalid_argument(
                    axis + " limits must have exactly 2 values [min, max], got " + std::to_string(lims.size()));
            }
            if (std::isnan(lims[0]) || std::isnan(lims[1]))
            {
                throw std::invalid_argument(axis + " limits must not be NaN");
            }
            if (lims[0] >= lims[1])
            {
                throw std::invalid_argument(
                    axis + " limits must satisfy min < max, got [" + std::to_string(lims[0]) + ", " +
                    std::to_string(lims[1]) + "]");
            }
            return AxisLimits{lims[0], lims[1]};
        }

        PCLPassthroughFilter::PCLPassthroughFilter(
            const std::vector<double> &x_lims,
            const std::vector<double> &y_lims,
            const std::vector<double> &z_lims)
            : params_(x_lims, y_lims, z_lims)
        {
        }

        void PCLPassthroughFilter::filter(const pcl::PointCloud<pcl::PointXYZ>::ConstPtr &cloud, pcl::PointCloud<pcl::PointXYZ> &filtered_cloud)
        {
            filtered_cloud.clear();
            const bool is_empty = cloud->empty();
            if (is_empty)
            {
                return;
            }
            crop_box_.setMin(Eigen::Vector4f(params_.x_limits.min, params_.y_limits.min, params_.z_limits.min, 1.0f));
            crop_box_.setMax(Eigen::Vector4f(params_.x_limits.max, params_.y_limits.max, params_.z_limits.max, 1.0f));
            crop_box_.setInputCloud(cloud);
            crop_box_.filter(filtered_cloud);
        }
    }
}
