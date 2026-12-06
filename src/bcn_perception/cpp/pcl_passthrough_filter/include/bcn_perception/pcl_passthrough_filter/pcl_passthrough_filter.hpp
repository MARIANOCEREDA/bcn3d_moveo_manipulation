#pragma once

#include <limits>
#include <string>
#include <vector>

#include <pcl/filters/crop_box.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "bcn_perception/common/common.hpp"

namespace bcn_perception
{
    namespace pcl_passthrough_filter
    {
        struct PassthroughParams
        {
                AxisLimits x_limits{
                    -std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity()};
                AxisLimits y_limits{
                    -std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity()};
                AxisLimits z_limits{
                    -std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity()};
        };

        class PCLPassthroughFilter
        {
            public:
                PCLPassthroughFilter();

                void filter(
                    const pcl::PointCloud<pcl::PointXYZ>::ConstPtr & cloud,
                    pcl::PointCloud<pcl::PointXYZ> & filtered_cloud);
                // Throws std::invalid_argument if any axis is not a valid [min, max] pair;
                // the previous limits are kept in that case.
                void set_limits(
                    const std::vector<double> & x_lims, const std::vector<double> & y_lims,
                    const std::vector<double> & z_lims);

            private:
                void apply_limits();

                PassthroughParams limits_;
                pcl::CropBox<pcl::PointXYZ> crop_box_;
        };
    } // namespace pcl_passthrough_filter
} // namespace bcn_perception
