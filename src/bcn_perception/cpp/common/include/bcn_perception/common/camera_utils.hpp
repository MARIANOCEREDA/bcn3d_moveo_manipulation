#pragma once

#include <array>
#include <optional>
#include <string>
#include <vector>

#include <sensor_msgs/msg/camera_info.hpp>

namespace bcn_perception
{

    using Point2 = std::array<double, 2>; ///< Pixel (u, v) [px].
    using Point3 = std::array<double, 3>; ///< Point (x, y, z) [m].

    /**
     * @brief Pinhole intrinsics of one camera, as in sensor_msgs/CameraInfo.
     * @details u = fx * x / z + cx, v = fy * y / z + cy, in the optical frame (z forward).
     * @note Distortion is stored but ignored: the depth image is already rectified.
     */
    struct CameraIntrinsics
    {
            int width{0};   ///< [px]
            int height{0};  ///< [px]
            double fx{0.0}; ///< Focal length x [px].
            double fy{0.0}; ///< Focal length y [px].
            double cx{0.0}; ///< Principal point x [px].
            double cy{0.0}; ///< Principal point y [px].
            std::string distortion_model{"plumb_bob"};
            std::vector<double> distortion; ///< D coefficients (k1 k2 t1 t2 k3 for plumb_bob).

            /** @throws std::invalid_argument if the size or focal lengths are not positive. */
            void validate() const;

            /** @brief Whether (u, v) lies inside the image. */
            bool contains(double u, double v) const;

            /**
             * @brief Optical-frame point to pixel.
             * @return Empty if the point is behind the camera or off the image.
             */
            std::optional<Point2> project(const Point3 & point) const;

            /**
             * @brief Pixel plus depth to an optical-frame point.
             * @param u Column [px].
             * @param v Row [px].
             * @param depth Depth along z [m].
             * @return Empty if the depth is not finite or not positive.
             */
            std::optional<Point3> deproject(double u, double v, double depth) const;

            /**
             * @brief Fills the intrinsics from a CameraInfo message.
             * @details Uses the rectified P matrix (distortion then zeroed), or K and D if P is unset
             * (uncalibrated driver).
             * @note Binning and ROI are ignored.
             * @throws std::invalid_argument if the result fails validate(); *this is then unchanged.
             */
            void from_camera_info_msg(const sensor_msgs::msg::CameraInfo & camera_info_msg);
    };

    /**
     * @brief Rigid transform from child_frame to parent_frame.
     * @details p_parent = rotation * p_child + translation, same as a TF lookup(parent, child).
     */
    struct CameraExtrinsics
    {
            std::string parent_frame;
            std::string child_frame;
            std::array<double, 9> rotation{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0}; ///< Row-major 3x3.
            Point3 translation{0.0, 0.0, 0.0};                                           ///< [m]

            /**
             * @brief Builds the transform from a TF quaternion (normalised here).
             * @throws std::invalid_argument if the quaternion is zero or not finite.
             */
            static CameraExtrinsics from_quaternion(
                const std::string & parent_frame, const std::string & child_frame, const Point3 & translation,
                double qx, double qy, double qz, double qw);

            /** @brief child_frame point to parent_frame. */
            Point3 transform(const Point3 & point) const;

            /** @brief Transform from parent_frame to child_frame. */
            CameraExtrinsics inverse() const;
    };

    /**
     * @brief Stereo camera calibration, for depth-image pixels to robot-frame points.
     * @details The depth image is registered to the left camera, so pixels are deprojected with
     * `left` and moved with `optical_to_base`. `right` and `left_to_right` are only needed for disparity.
     */
    struct StereoCameraInfo
    {
            CameraIntrinsics left;
            CameraIntrinsics right;
            std::string optical_frame{"camera_left_camera_optical_frame"}; ///< Left optical frame.

            CameraExtrinsics left_to_right;   ///< Left optical frame to right optical frame.
            CameraExtrinsics optical_to_base; ///< optical_frame to base_link (or world).

            double depth_scale{1.0}; ///< Metres per depth unit: 1.0 for 32FC1, 0.001 for 16UC1.
            double min_depth{0.1};   ///< [m], ZED Mini range.
            double max_depth{15.0};  ///< [m], ZED Mini range.

            /** @throws std::invalid_argument if a camera, depth_scale or the depth range is invalid. */
            void validate() const;

            /** @brief Distance between the optical centres [m]. */
            double baseline() const;

            /**
             * @brief Depth-image pixel to a point in optical_to_base.parent_frame.
             * @param u Column [px].
             * @param v Row [px].
             * @param raw_depth Depth-image value, scaled by depth_scale.
             * @return Empty for holes and depths outside [min_depth, max_depth].
             */
            std::optional<Point3> pixel_to_base(double u, double v, double raw_depth) const;
    };
} // namespace bcn_perception
