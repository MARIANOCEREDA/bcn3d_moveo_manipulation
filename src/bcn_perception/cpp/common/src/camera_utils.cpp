#include "bcn_perception/common/camera_utils.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>

namespace bcn_perception
{
    void CameraIntrinsics::validate() const
    {
        if (width <= 0 || height <= 0) {
            throw std::invalid_argument(
                "camera size must be positive, got " + std::to_string(width) + "x" + std::to_string(height));
        }
        if (!(fx > 0.0) || !(fy > 0.0)) {
            throw std::invalid_argument(
                "focal lengths must be positive, got fx=" + std::to_string(fx) + " fy=" + std::to_string(fy));
        }
        if (!std::isfinite(cx) || !std::isfinite(cy)) {
            throw std::invalid_argument("principal point must be finite");
        }
    }

    void CameraIntrinsics::from_camera_info_msg(const sensor_msgs::msg::CameraInfo & camera_info_msg)
    {
        // P holds the intrinsics of the rectified image, which is what the depth image is.
        const auto & p = camera_info_msg.p;
        const bool has_p = p[0] > 0.0 && p[5] > 0.0;

        // Filled in a copy so a failed validate() leaves *this unchanged.
        CameraIntrinsics result;
        result.width = static_cast<int>(camera_info_msg.width);
        result.height = static_cast<int>(camera_info_msg.height);
        result.distortion_model = camera_info_msg.distortion_model;
        if (has_p) {
            result.fx = p[0];
            result.fy = p[5];
            result.cx = p[2];
            result.cy = p[6];
            // Rectified image: no distortion left.
            result.distortion.assign(camera_info_msg.d.size(), 0.0);
        } else {
            const auto & k = camera_info_msg.k;
            result.fx = k[0];
            result.fy = k[4];
            result.cx = k[2];
            result.cy = k[5];
            result.distortion = camera_info_msg.d;
        }

        result.validate();
        *this = std::move(result);
    }

    bool CameraIntrinsics::contains(double u, double v) const
    {
        return u >= 0.0 && v >= 0.0 && u < static_cast<double>(width) && v < static_cast<double>(height);
    }

    std::optional<Point2> CameraIntrinsics::project(const Point3 & point) const
    {
        const double z = point[2];
        if (!(z > 0.0) || !std::isfinite(z)) {
            return std::nullopt;
        }
        const double u = fx * point[0] / z + cx;
        const double v = fy * point[1] / z + cy;
        if (!contains(u, v)) {
            return std::nullopt;
        }
        return Point2{u, v};
    }

    std::optional<Point3> CameraIntrinsics::deproject(double u, double v, double depth) const
    {
        if (!std::isfinite(depth) || depth <= 0.0) {
            return std::nullopt;
        }
        return Point3{(u - cx) * depth / fx, (v - cy) * depth / fy, depth};
    }

    CameraExtrinsics CameraExtrinsics::from_quaternion(
        const std::string & parent_frame, const std::string & child_frame, const Point3 & translation,
        double qx, double qy, double qz, double qw)
    {
        const double norm = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
        if (!(norm > 0.0) || !std::isfinite(norm)) {
            throw std::invalid_argument("quaternion must be finite and non-zero");
        }
        qx /= norm;
        qy /= norm;
        qz /= norm;
        qw /= norm;

        CameraExtrinsics t;
        t.parent_frame = parent_frame;
        t.child_frame = child_frame;
        t.translation = translation;
        t.rotation = {1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qz * qw),
                      2.0 * (qx * qz + qy * qw),       2.0 * (qx * qy + qz * qw),
                      1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qx * qw),
                      2.0 * (qx * qz - qy * qw),       2.0 * (qy * qz + qx * qw),
                      1.0 - 2.0 * (qx * qx + qy * qy)};
        return t;
    }

    Point3 CameraExtrinsics::transform(const Point3 & p) const
    {
        const auto & r = rotation;
        return Point3{
            r[0] * p[0] + r[1] * p[1] + r[2] * p[2] + translation[0],
            r[3] * p[0] + r[4] * p[1] + r[5] * p[2] + translation[1],
            r[6] * p[0] + r[7] * p[1] + r[8] * p[2] + translation[2]};
    }

    CameraExtrinsics CameraExtrinsics::inverse() const
    {
        // R^-1 = R^T, t^-1 = -R^T t
        const auto & r = rotation;
        CameraExtrinsics inv;
        inv.parent_frame = child_frame;
        inv.child_frame = parent_frame;
        inv.rotation = {r[0], r[3], r[6], r[1], r[4], r[7], r[2], r[5], r[8]};
        const auto & t = translation;
        inv.translation = {
            -(r[0] * t[0] + r[3] * t[1] + r[6] * t[2]), -(r[1] * t[0] + r[4] * t[1] + r[7] * t[2]),
            -(r[2] * t[0] + r[5] * t[1] + r[8] * t[2])};
        return inv;
    }

    void StereoCameraInfo::validate() const
    {
        left.validate();
        right.validate();
        if (!(depth_scale > 0.0) || !std::isfinite(depth_scale)) {
            throw std::invalid_argument("depth_scale must be positive, got " + std::to_string(depth_scale));
        }
        if (!(min_depth >= 0.0) || !(min_depth < max_depth)) {
            throw std::invalid_argument(
                "depth range must satisfy 0 <= min < max, got [" + std::to_string(min_depth) + ", " +
                std::to_string(max_depth) + "]");
        }
    }

    double StereoCameraInfo::baseline() const
    {
        const auto & t = left_to_right.translation;
        return std::sqrt(t[0] * t[0] + t[1] * t[1] + t[2] * t[2]);
    }

    std::optional<Point3> StereoCameraInfo::pixel_to_base(double u, double v, double raw_depth) const
    {
        const double depth = raw_depth * depth_scale;
        if (depth < min_depth || depth > max_depth) {
            return std::nullopt;
        }
        const auto point = left.deproject(u, v, depth);
        if (!point) {
            return std::nullopt;
        }
        return optical_to_base.transform(*point);
    }
} // namespace bcn_perception
