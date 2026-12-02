#pragma once

#include <string>
#include <vector>

#include <pcl/filters/crop_box.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace bcn_perception
{
    namespace pcl_passthrough_filter
    {
        struct AxisLimits
        {
            double min;
            double max;
        };

        struct PassthroughParams
        {
            AxisLimits x_limits;
            AxisLimits y_limits;
            AxisLimits z_limits;

            PassthroughParams(
                const std::vector<double> &x_lims,
                const std::vector<double> &y_lims,
                const std::vector<double> &z_lims);

        private:
            static AxisLimits to_axis_limits(const std::string &axis, const std::vector<double> &lims);
        };

        class PCLPassthroughFilter
        {
        public:
            PCLPassthroughFilter(
                const std::vector<double> &x_lims,
                const std::vector<double> &y_lims,
                const std::vector<double> &z_lims);

            void filter(const pcl::PointCloud<pcl::PointXYZ>::ConstPtr &cloud, pcl::PointCloud<pcl::PointXYZ> &filtered_cloud);

        private:
            PassthroughParams params_;
            pcl::CropBox<pcl::PointXYZ> crop_box_;
        };
    }
}
