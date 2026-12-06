#include "bcn_perception/depth_image_filter/depth_image_filter.hpp"

#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <utility>

namespace bcn_perception
{
    namespace depth_image_filter
    {
        namespace
        {
            constexpr double kInf = std::numeric_limits<double>::infinity();
            constexpr double kMetresPerMillimetre = 0.001;
        } // namespace

        DepthImageFilter::DepthImageFilter()
            : limits_{{-kInf, kInf}, {-kInf, kInf}, {-kInf, kInf}}
        {
        }

        void DepthImageFilter::set_camera(
            const CameraIntrinsics & intrinsics, const CameraExtrinsics & optical_to_limits)
        {
            intrinsics.validate();
            const auto & r = optical_to_limits.rotation;
            std::vector<Point3> rays;
            rays.reserve(static_cast<std::size_t>(intrinsics.width) * intrinsics.height);
            for (int v = 0; v < intrinsics.height; ++v) {
                const double y = (v - intrinsics.cy) / intrinsics.fy;
                for (int u = 0; u < intrinsics.width; ++u) {
                    const double x = (u - intrinsics.cx) / intrinsics.fx;
                    rays.push_back(Point3{
                        r[0] * x + r[1] * y + r[2], r[3] * x + r[4] * y + r[5], r[6] * x + r[7] * y + r[8]});
                }
            }
            rays_ = std::move(rays);
            origin_ = optical_to_limits.translation;
            width_ = intrinsics.width;
            height_ = intrinsics.height;
        }

        bool DepthImageFilter::has_camera() const
        {
            return !rays_.empty();
        }

        void DepthImageFilter::set_limits(const AxisLimitsPcl & limits)
        {
            limits_ = limits;
        }

        void DepthImageFilter::filter(cv::Mat & depth) const
        {
            if (!has_camera()) {
                throw std::runtime_error("DepthImageFilter: no camera set");
            }
            if (depth.cols != width_ || depth.rows != height_) {
                throw std::invalid_argument("DepthImageFilter: depth image size doesn't match the camera");
            }
            switch (depth.type()) {
                case CV_32FC1:
                    filter_pixels<float>(depth, 1.0, std::numeric_limits<float>::quiet_NaN());
                    break;
                case CV_16UC1:
                    filter_pixels<std::uint16_t>(depth, kMetresPerMillimetre, 0);
                    break;
                default:
                    throw std::invalid_argument("DepthImageFilter: depth must be CV_32FC1 or CV_16UC1");
            }
        }

        template<typename T>
        void DepthImageFilter::filter_pixels(cv::Mat & depth, double metres_per_unit, T rejected_value) const
        {
            for (int v = 0; v < depth.rows; ++v) {
                T * row = depth.ptr<T>(v);
                const Point3 * ray = &rays_[static_cast<std::size_t>(v) * width_];
                for (int u = 0; u < depth.cols; ++u) {
                    const double d = static_cast<double>(row[u]) * metres_per_unit;
                    if (!std::isfinite(d) || d <= 0.0) {
                        continue;
                    }
                    const Point3 point{
                        origin_[0] + d * ray[u][0], origin_[1] + d * ray[u][1], origin_[2] + d * ray[u][2]};
                    if (!contains(point)) {
                        row[u] = rejected_value;
                    }
                }
            }
        }

        bool DepthImageFilter::contains(const Point3 & point) const
        {
            return point[0] >= limits_.x_limits.min && point[0] <= limits_.x_limits.max &&
                   point[1] >= limits_.y_limits.min && point[1] <= limits_.y_limits.max &&
                   point[2] >= limits_.z_limits.min && point[2] <= limits_.z_limits.max;
        }
    } // namespace depth_image_filter
} // namespace bcn_perception
