#pragma once

#include <cstddef>
#include <limits>
#include <vector>

#include <Eigen/Core>
#include <opencv2/core.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "bcn_perception/common/camera_utils.hpp"

namespace bcn_perception
{
    namespace workspace_segmenter
    {
        /**
         * @brief Keeps the depth-image pixels of the objects standing on the workspace plane.
         * @details Everything is in the depth image's optical frame. A pixel is an object if its point
         * lies within [min_height, max_height] above the plane and its foot on the plane falls inside
         * the convex hull of the plane's inliers.
         */
        class WorkspaceSegmenter
        {
            public:
                /**
                 * @brief Sets the depth-image intrinsics and precomputes the per-pixel viewing rays.
                 * @throws std::invalid_argument if intrinsics fails validate().
                 */
                void set_camera(const CameraIntrinsics & intrinsics);

                bool has_camera() const;

                /**
                 * @brief Backprojects a depth image to an organised cloud, one point per pixel.
                 * @param depth CV_32FC1 [m] or CV_16UC1 [mm].
                 * @param[out] cloud Optical frame, width x height; holes are NaN and is_dense is false.
                 * @param max_depth Pixels deeper than this [m] become NaN too.
                 * @throws std::runtime_error if no camera is set.
                 * @throws std::invalid_argument if the type or size doesn't match the camera.
                 */
                void to_cloud(
                    const cv::Mat & depth, pcl::PointCloud<pcl::PointXYZ> & cloud,
                    float max_depth = std::numeric_limits<float>::infinity()) const;

                /**
                 * @brief Sets the workspace plane and its extent.
                 * @param plane n·p + d = 0 in the optical frame, unit n pointing to the camera.
                 * @param cloud Cloud that the inliers index, in the optical frame.
                 * @param inliers Plane inliers; their convex hull on the plane is the workspace.
                 * @throws std::invalid_argument if n is not unit length or the hull has no area.
                 */
                void set_workspace(
                    const Eigen::Vector4f & plane, const pcl::PointCloud<pcl::PointXYZ> & cloud,
                    const pcl::Indices & inliers);

                bool has_workspace() const;

                /**
                 * @brief Height band above the plane in which points are kept [m].
                 * @throws std::invalid_argument unless 0 <= min_height < max_height.
                 */
                void set_height_limits(double min_height, double max_height);

                /**
                 * @brief Sets every pixel that is not an object to 0, in place, holes included.
                 * @param[in,out] depth CV_32FC1 [m] or CV_16UC1 [mm].
                 * @param[out] objects If not null, the kept points (optical frame, unorganised).
                 * @return Number of kept pixels.
                 * @throws std::runtime_error if no camera or workspace is set.
                 * @throws std::invalid_argument if the type or size doesn't match the camera.
                 */
                std::size_t segment(cv::Mat & depth, pcl::PointCloud<pcl::PointXYZ> * objects = nullptr) const;

            private:
                template<typename T>
                std::size_t segment_pixels(
                    cv::Mat & depth, float metres_per_unit, pcl::PointCloud<pcl::PointXYZ> * objects) const;

                /** @return Metres per depth unit. */
                float check_depth(const cv::Mat & depth) const;

                bool is_object(const Eigen::Vector3f & point) const;

                int width_{0};
                int height_{0};
                std::vector<float> ray_x_; ///< x/z of the viewing ray, per column.
                std::vector<float> ray_y_; ///< y/z of the viewing ray, per row.

                Eigen::Vector4f plane_{Eigen::Vector4f::Zero()};
                Eigen::Vector3f axis_u_{Eigen::Vector3f::Zero()}; ///< In-plane axes, with the normal a right-handed frame.
                Eigen::Vector3f axis_v_{Eigen::Vector3f::Zero()};
                std::vector<Eigen::Vector2f> hull_; ///< Counter-clockwise, in (axis_u_, axis_v_) coordinates [m].

                float min_height_{0.015F};
                float max_height_{0.5F};
        };
    } // namespace workspace_segmenter
} // namespace bcn_perception
