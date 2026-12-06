#include "bcn_perception/object_localizer/object_localizer.hpp"

#include <cstdint>
#include <stdexcept>
#include <utility>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

namespace bcn_perception
{
    namespace object_localizer
    {
        namespace
        {
            // Typed on the depth image so the per-pixel loop has no type switch.
            template <typename DepthT>
            void group_points(
                const cv::Mat & depth, const cv::Mat & labels, const StereoCameraInfo & camera_info,
                std::vector<std::vector<Point3>> & points_per_label)
            {
                for (int v = 0; v < labels.rows; ++v) {
                    const auto * label_row = labels.ptr<int32_t>(v);
                    const auto * depth_row = depth.ptr<DepthT>(v);
                    for (int u = 0; u < labels.cols; ++u) {
                        const int32_t label = label_row[u];
                        if (label <= 0) {
                            continue;
                        }
                        const auto point = camera_info.pixel_to_base(u, v, static_cast<double>(depth_row[u]));
                        if (point) {
                            points_per_label[label].push_back(*point);
                        }
                    }
                }
            }
        } // namespace

        ObjectLocalizer::ObjectLocalizer() = default;

        void ObjectLocalizer::set_camera_info(const StereoCameraInfo & camera_info)
        {
            camera_info_ = camera_info;
            camera_info.validate();
            camera_info_received_ = true;
        }

        bool ObjectLocalizer::is_mask_valid(const cv::Mat & mask) const
        {
            bool is_valid = true;
            if (mask.empty())
                is_valid = false;
            if (mask.dims != 2)
                is_valid = false;
            if (mask.channels() != 1)
                is_valid = false;
            if (mask.depth() != CV_8U && mask.depth() != CV_8S)
                is_valid = false;
            return is_valid;
        }

        std::vector<std::vector<Point3>>
        ObjectLocalizer::group_points_by_label(const cv::Mat & depth, const cv::Mat & labels, int n_labels)
        {
            if (depth.size() != labels.size()) {
                throw std::invalid_argument("depth and mask must have the same size");
            }

            std::vector<std::vector<Point3>> points_per_label(static_cast<size_t>(n_labels));
            switch (depth.type()) {
            case CV_32FC1:
                group_points<float>(depth, labels, camera_info_, points_per_label);
                break;
            case CV_16UC1:
                group_points<uint16_t>(depth, labels, camera_info_, points_per_label);
                break;
            default:
                throw std::invalid_argument("depth must be CV_32FC1 or CV_16UC1");
            }
            return points_per_label;
        }

        Cluster ObjectLocalizer::locate_object(const std::vector<Point3> & points) const
        {
            static_assert(sizeof(Point3) == 3 * sizeof(double), "Point3 must be 3 packed doubles");
            const cv::Mat m(
                static_cast<int>(points.size()), 3, CV_64F, const_cast<double *>(points.front().data()));

            cv::Scalar mean, stddev;
            cv::meanStdDev(m.reshape(3), mean, stddev);

            cv::Mat inliers(m.rows, 1, CV_8U, cv::Scalar(255));
            for (int a = 0; a < 3; ++a) {
                inliers &= cv::abs(m.col(a) - mean[a]) <= kOutlierSigma * stddev[a];
            }

            Point3 lo{}, hi{};
            for (int a = 0; a < 3; ++a) {
                cv::minMaxLoc(m.col(a), &lo[a], &hi[a], nullptr, nullptr, inliers);
            }

            ClusterPose pose{(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0, (lo[2] + hi[2]) / 2.0};
            pose.frame_id = camera_info_.optical_to_base.parent_frame;
            const ClusterSize size{hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]};
            return Cluster{pose, size};
        }

        void ObjectLocalizer::preprocess_mask(const cv::Mat & mask, cv::Mat & clean_mask) const
        {
            const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(5, 5));
            cv::morphologyEx(mask, clean_mask, cv::MORPH_OPEN, kernel);
            cv::morphologyEx(clean_mask, clean_mask, cv::MORPH_CLOSE, kernel);
        }

        void ObjectLocalizer::locate_objects(
            const cv::Mat & depth, const cv::Mat & mask, std::vector<Cluster> & objects)
        {
            objects.clear();

            if (!camera_info_received_) {
                return;
            }

            if (!is_mask_valid(mask)) {
                throw std::invalid_argument("Invalid input mask");
            }

            cv::Mat clean_mask;
            preprocess_mask(mask, clean_mask);

            cv::Mat labels, stats, centroids;
            int n = cv::connectedComponentsWithStats(clean_mask, labels, stats, centroids, 8, CV_32S);

            const auto points_per_label = group_points_by_label(depth, labels, n);

            // Start from 1, since 0 is the label for the background.
            for (int label = 1; label < n; ++label) {
                const auto & points = points_per_label[static_cast<size_t>(label)];
                if (points.empty()) {
                    continue;
                }
                Cluster object = locate_object(points);
                object.bbox = cv::Rect(
                    stats.at<int>(label, cv::CC_STAT_LEFT), stats.at<int>(label, cv::CC_STAT_TOP),
                    stats.at<int>(label, cv::CC_STAT_WIDTH), stats.at<int>(label, cv::CC_STAT_HEIGHT));
                objects.push_back(std::move(object));
            }
        }
    } // namespace object_localizer
} // namespace bcn_perception
