#include "bcn_perception/workspace_segmenter/workspace_segmenter.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <utility>

#include <opencv2/imgproc.hpp>

namespace bcn_perception
{
    namespace workspace_segmenter
    {
        namespace
        {
            constexpr float kMetresPerMillimetre = 0.001F;
            constexpr float kUnitNormalTolerance = 1e-3F;
            constexpr double kMinHullArea = 1e-4; ///< [m^2]

            double signed_area(const std::vector<Eigen::Vector2f> & polygon)
            {
                double area = 0.0;
                for (std::size_t i = 0; i < polygon.size(); ++i) {
                    const auto & a = polygon[i];
                    const auto & b = polygon[(i + 1) % polygon.size()];
                    area += static_cast<double>(a.x()) * b.y() - static_cast<double>(b.x()) * a.y();
                }
                return 0.5 * area;
            }
        } // namespace

        void WorkspaceSegmenter::set_camera(const CameraIntrinsics & intrinsics)
        {
            intrinsics.validate();
            std::vector<float> ray_x(static_cast<std::size_t>(intrinsics.width));
            std::vector<float> ray_y(static_cast<std::size_t>(intrinsics.height));
            for (int u = 0; u < intrinsics.width; ++u) {
                ray_x[static_cast<std::size_t>(u)] = static_cast<float>((u - intrinsics.cx) / intrinsics.fx);
            }
            for (int v = 0; v < intrinsics.height; ++v) {
                ray_y[static_cast<std::size_t>(v)] = static_cast<float>((v - intrinsics.cy) / intrinsics.fy);
            }
            ray_x_ = std::move(ray_x);
            ray_y_ = std::move(ray_y);
            width_ = intrinsics.width;
            height_ = intrinsics.height;
        }

        bool WorkspaceSegmenter::has_camera() const
        {
            return !ray_x_.empty();
        }

        float WorkspaceSegmenter::check_depth(const cv::Mat & depth) const
        {
            if (!has_camera()) {
                throw std::runtime_error("WorkspaceSegmenter: no camera set");
            }
            if (depth.cols != width_ || depth.rows != height_) {
                throw std::invalid_argument("WorkspaceSegmenter: depth image size doesn't match the camera");
            }
            switch (depth.type()) {
                case CV_32FC1:
                    return 1.0F;
                case CV_16UC1:
                    return kMetresPerMillimetre;
                default:
                    throw std::invalid_argument("WorkspaceSegmenter: depth must be CV_32FC1 or CV_16UC1");
            }
        }

        void WorkspaceSegmenter::to_cloud(
            const cv::Mat & depth, pcl::PointCloud<pcl::PointXYZ> & cloud, float max_depth) const
        {
            const float metres_per_unit = check_depth(depth);
            cloud.resize(static_cast<std::size_t>(width_) * height_);
            cloud.width = static_cast<std::uint32_t>(width_);
            cloud.height = static_cast<std::uint32_t>(height_);
            cloud.is_dense = false;

            const auto fill = [&](auto depth_unit) {
                using T = decltype(depth_unit);
                constexpr float nan = std::numeric_limits<float>::quiet_NaN();
                for (int v = 0; v < height_; ++v) {
                    const T * row = depth.ptr<T>(v);
                    const float ray_y = ray_y_[static_cast<std::size_t>(v)];
                    for (int u = 0; u < width_; ++u) {
                        const float d = static_cast<float>(row[u]) * metres_per_unit;
                        auto & point = cloud.at(u, v);
                        if (std::isfinite(d) && d > 0.0F && d <= max_depth) {
                            point = pcl::PointXYZ(d * ray_x_[static_cast<std::size_t>(u)], d * ray_y, d);
                        } else {
                            point = pcl::PointXYZ(nan, nan, nan);
                        }
                    }
                }
            };
            if (depth.type() == CV_32FC1) {
                fill(float{});
            } else {
                fill(std::uint16_t{});
            }
        }

        void WorkspaceSegmenter::set_workspace(
            const Eigen::Vector4f & plane, const pcl::PointCloud<pcl::PointXYZ> & cloud, const pcl::Indices & inliers)
        {
            const Eigen::Vector3f normal = plane.head<3>();
            if (!(std::abs(normal.norm() - 1.0F) <= kUnitNormalTolerance)) {
                throw std::invalid_argument("WorkspaceSegmenter: the plane normal must be unit length");
            }
            const Eigen::Vector3f helper =
                std::abs(normal.x()) < 0.9F ? Eigen::Vector3f::UnitX() : Eigen::Vector3f::UnitY();
            const Eigen::Vector3f axis_u = normal.cross(helper).normalized();
            const Eigen::Vector3f axis_v = normal.cross(axis_u);

            std::vector<cv::Point2f> projected;
            projected.reserve(inliers.size());
            for (const auto index : inliers) {
                const auto point = cloud[static_cast<std::size_t>(index)].getVector3fMap();
                if (point.allFinite()) {
                    projected.emplace_back(axis_u.dot(point), axis_v.dot(point));
                }
            }
            if (projected.size() < 3) {
                throw std::invalid_argument("WorkspaceSegmenter: the plane needs at least 3 finite inliers");
            }
            std::vector<cv::Point2f> hull_points;
            cv::convexHull(projected, hull_points);
            std::vector<Eigen::Vector2f> hull;
            hull.reserve(hull_points.size());
            for (const auto & p : hull_points) {
                hull.emplace_back(p.x, p.y);
            }
            const double area = signed_area(hull);
            if (std::abs(area) < kMinHullArea) {
                throw std::invalid_argument("WorkspaceSegmenter: the plane inliers span no area");
            }
            if (area < 0.0) {
                std::reverse(hull.begin(), hull.end());
            }

            plane_ = plane;
            axis_u_ = axis_u;
            axis_v_ = axis_v;
            hull_ = std::move(hull);
        }

        bool WorkspaceSegmenter::has_workspace() const
        {
            return !hull_.empty();
        }

        void WorkspaceSegmenter::set_height_limits(double min_height, double max_height)
        {
            if (!(min_height >= 0.0) || !(min_height < max_height)) {
                throw std::invalid_argument(
                    "WorkspaceSegmenter: height limits must satisfy 0 <= min < max, got [" +
                    std::to_string(min_height) + ", " + std::to_string(max_height) + "]");
            }
            min_height_ = static_cast<float>(min_height);
            max_height_ = static_cast<float>(max_height);
        }

        std::size_t WorkspaceSegmenter::segment(cv::Mat & depth, pcl::PointCloud<pcl::PointXYZ> * objects) const
        {
            const float metres_per_unit = check_depth(depth);
            if (!has_workspace()) {
                throw std::runtime_error("WorkspaceSegmenter: no workspace set");
            }
            if (objects) {
                objects->clear();
            }
            if (depth.type() == CV_32FC1) {
                return segment_pixels<float>(depth, metres_per_unit, objects);
            }
            return segment_pixels<std::uint16_t>(depth, metres_per_unit, objects);
        }

        template<typename T>
        std::size_t WorkspaceSegmenter::segment_pixels(
            cv::Mat & depth, float metres_per_unit, pcl::PointCloud<pcl::PointXYZ> * objects) const
        {
            std::size_t kept = 0;
            for (int v = 0; v < height_; ++v) {
                T * row = depth.ptr<T>(v);
                const float ray_y = ray_y_[static_cast<std::size_t>(v)];
                for (int u = 0; u < width_; ++u) {
                    const float d = static_cast<float>(row[u]) * metres_per_unit;
                    if (std::isfinite(d) && d > 0.0F) {
                        const Eigen::Vector3f point(d * ray_x_[static_cast<std::size_t>(u)], d * ray_y, d);
                        if (is_object(point)) {
                            ++kept;
                            if (objects) {
                                objects->push_back(pcl::PointXYZ(point.x(), point.y(), point.z()));
                            }
                            continue;
                        }
                    }
                    row[u] = T{0};
                }
            }
            return kept;
        }

        bool WorkspaceSegmenter::is_object(const Eigen::Vector3f & point) const
        {
            const float height = plane_.head<3>().dot(point) + plane_[3];
            if (height < min_height_ || height > max_height_) {
                return false;
            }
            const Eigen::Vector2f foot(axis_u_.dot(point), axis_v_.dot(point));
            for (std::size_t i = 0; i < hull_.size(); ++i) {
                const Eigen::Vector2f edge = hull_[(i + 1) % hull_.size()] - hull_[i];
                const Eigen::Vector2f to_foot = foot - hull_[i];
                if (edge.x() * to_foot.y() - edge.y() * to_foot.x() < 0.0F) {
                    return false;
                }
            }
            return true;
        }
    } // namespace workspace_segmenter
} // namespace bcn_perception
