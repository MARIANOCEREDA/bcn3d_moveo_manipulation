#pragma once

#include <atomic>
#include <vector>

#include <opencv2/core.hpp>

#include "bcn_perception/common/camera_utils.hpp"
#include "bcn_perception/common/common.hpp"

namespace bcn_perception
{
    namespace object_localizer
    {
        /**
         * @brief 3D poses and sizes of the objects marked in a depth-image mask.
         * @details Mask pixels are split into objects in image space, then deprojected with the
         * depth image into base_link.
         */
        class ObjectLocalizer
        {
            public:
                ObjectLocalizer();

                /**
                 * @brief Sets the calibration used to deproject depth pixels into base_link.
                 * @throws std::invalid_argument if camera_info fails validate().
                 */
                void set_camera_info(const StereoCameraInfo & camera_info);

                /**
                 * @brief Finds the objects in the mask.
                 * @param depth Depth image, CV_32FC1 or CV_16UC1, scaled by StereoCameraInfo::depth_scale.
                 * @param mask CV_8UC1, non-zero on object pixels, same size as depth.
                 * @param[out] objects One pose and size per object in base_link, plus its pixel
                 * bounding box in the cleaned mask; cleared first.
                 * @throws std::runtime_error if no camera info has been set.
                 * @throws std::invalid_argument if the image types or sizes don't match.
                 */
                void
                locate_objects(const cv::Mat & depth, const cv::Mat & mask, std::vector<Cluster> & objects);

            private:
                /**
                 * @brief Deprojects the labelled pixels into base_link, grouped by label, in one pass.
                 * @param labels CV_32S output of connectedComponents, same size as depth.
                 * @param n_labels Number of labels, background (0) included.
                 * @return Points of label k at index k. Holes and out-of-range depths are skipped.
                 * @throws std::invalid_argument if depth is not CV_32FC1/CV_16UC1 or its size differs.
                 */
                std::vector<std::vector<Point3>>
                group_points_by_label(const cv::Mat & depth, const cv::Mat & labels, int n_labels);

                /** @brief Mask after a 5x5 open (removes specks) and close (fills small gaps). */
                void preprocess_mask(const cv::Mat & mask, cv::Mat & clean_mask) const;

                /**
                 * @brief Axis-aligned box of one object in base_link.
                 * @details Points farther than kOutlierSigma standard deviations from the mean on any axis
                 * are dropped first, so flying pixels at the edges don't grow the box.
                 * @param points The object's points in base_link, not empty.
                 */
                Cluster locate_object(const std::vector<Point3> & points) const;

                /**
                 * @brief Check if a mask is valid: A mask is considered valid if:
                 * it is not empty, it has 2 dims only, it has 1 channel and the type is either CV_8U or CV_8S
                 * @param mask the input binary mask.
                 * @returns bool true if the mask is valid, false if not.
                 */
                bool is_mask_valid(const cv::Mat & mask) const;

                static constexpr double kOutlierSigma = 2.5; ///< Inlier band, in standard deviations.

                StereoCameraInfo camera_info_; ///< Valid once camera_info_received_ is true.
                std::atomic<bool> camera_info_received_{false};
        };
    } // namespace object_localizer
} // namespace bcn_perception
