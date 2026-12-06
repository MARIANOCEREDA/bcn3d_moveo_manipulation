#pragma once

#include <vector>

#include <opencv2/core.hpp>

#include "bcn_perception/common/camera_utils.hpp"
#include "bcn_perception/common/common.hpp"

namespace bcn_perception
{
    namespace depth_image_filter
    {
        /**
         * @brief Blanks the depth pixels whose point lies outside x/y/z limits.
         * @details The depth-image counterpart of PCLPassthroughFilter: pixels are deprojected and
         * tested in the frame the limits are expressed in (optical_to_limits.parent_frame).
         */
        class DepthImageFilter
        {
            public:
                DepthImageFilter();

                /**
                 * @brief Sets the camera model and precomputes one viewing ray per pixel.
                 * @param intrinsics Intrinsics of the depth image.
                 * @param optical_to_limits Depth-image frame to the frame of the limits.
                 * @throws std::invalid_argument if intrinsics fails validate().
                 */
                void set_camera(const CameraIntrinsics & intrinsics, const CameraExtrinsics & optical_to_limits);

                /** @brief Whether set_camera() has been called. */
                bool has_camera() const;

                /** @brief Limits [m] in optical_to_limits.parent_frame. Infinite bounds are allowed. */
                void set_limits(const AxisLimitsPcl & limits);

                /**
                 * @brief Filters the image in place.
                 * @param[in,out] depth CV_32FC1 [m] or CV_16UC1 [mm]. Rejected pixels become NaN or 0.
                 * @throws std::runtime_error if no camera has been set.
                 * @throws std::invalid_argument if the type or size doesn't match the camera.
                 */
                void filter(cv::Mat & depth) const;

            private:
                template<typename T>
                void filter_pixels(cv::Mat & depth, double metres_per_unit, T rejected_value) const;

                bool contains(const Point3 & point) const;

                int width_{0};
                int height_{0};
                std::vector<Point3> rays_; ///< Per pixel, row-major: point at 1 m depth minus origin_.
                Point3 origin_{0.0, 0.0, 0.0}; ///< Optical centre in the limits frame.
                AxisLimitsPcl limits_;
        };
    } // namespace depth_image_filter
} // namespace bcn_perception
