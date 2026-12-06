#pragma once

#include <string>
#include <vector>

#include <opencv2/opencv.hpp>

namespace bcn_perception
{

    /** @brief Extent of a point-cloud cluster [m]. */
    struct ClusterSize
    {
            double x;
            double y;
            double z;
            ClusterSize(double x, double y, double z) : x(x), y(y), z(z) {};
    };

    /** @brief Position of a cluster [m] in frame_id. */
    struct ClusterPose
    {
            double x;
            double y;
            double z;
            std::string frame_id;
            ClusterPose(double x, double y, double z) : x(x), y(y), z(z) {};
    };

    /** @brief Pose and size of a cluster. */
    struct Cluster
    {
            ClusterPose pose;
            ClusterSize size;
            cv::Rect bbox{}; ///< Bounding box of the cluster's pixels in the depth image [px].
    };

    /** @brief [min, max] range on one axis. */
    struct AxisLimits
    {
            double min;
            double max;
    };

    /** @brief x/y/z limits of a point-cloud box. */
    struct AxisLimitsPcl
    {
            AxisLimits x_limits;
            AxisLimits y_limits;
            AxisLimits z_limits;
    };

    /**
     * @brief Builds AxisLimits from a [min, max] vector.
     * @param axis Axis name, for error messages.
     * @param lims Exactly two values, min < max.
     * @throws std::invalid_argument if lims has the wrong size, contains NaN, or min >= max.
     */
    AxisLimits to_axis_limits(const std::string & axis, const std::vector<double> & lims);

    /**
     * @brief Builds a mask from a depth image.
     * @todo Not implemented yet.
     */
    void mask_from_depth(const cv::Mat & depth_image, std::vector<double> thresholds);
} // namespace bcn_perception
