#include "bcn_perception/plane_limits_finder/plane_limits_finder.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <limits>
#include <memory>
#include <numeric>
#include <stdexcept>
#include <string>
#include <utility>

#include <pcl/common/centroid.h>
#include <pcl/common/eigen.h>
#include <pcl/common/point_tests.h>

namespace bcn_perception
{
    namespace plane_limits_finder
    {
        PlaneLimitsFinder::PlaneLimitsFinder()
        {
            init_models(std::make_shared<const pcl::PointCloud<pcl::PointXYZ>>());
        }

        PlaneLimitsFinder::PlaneLimitsFinder(const PlaneLimitsFinder & other)
        {
            init_models(other.plane_model_->getInputCloud());
        }

        PlaneLimitsFinder & PlaneLimitsFinder::operator=(const PlaneLimitsFinder & other)
        {
            if (this != &other) {
                init_models(other.plane_model_->getInputCloud());
            }
            return *this;
        }

        PlaneLimitsFinder::~PlaneLimitsFinder() = default;

        void PlaneLimitsFinder::init_models(const pcl::PointCloud<pcl::PointXYZ>::ConstPtr & cloud)
        {
            plane_model_ = std::make_shared<pcl::SampleConsensusModelPlane<pcl::PointXYZ>>(cloud);
            ransac_model_ = std::make_shared<pcl::RandomSampleConsensus<pcl::PointXYZ>>(plane_model_, kDistanceThresh);
            ransac_model_->setProbability(kProbability);
            ransac_model_->setMaxIterations(kMaxIterations);
        }

        void PlaneLimitsFinder::find_plane(
            const pcl::PointCloud<pcl::PointXYZ>::ConstPtr & input_cloud, Eigen::Vector4f & plane,
            pcl::Indices & inliers)
        {
            const std::size_t min_points = 3;
            if (!input_cloud || input_cloud->size() < min_points) {
                throw std::invalid_argument("find_plane needs a cloud with at least 3 points");
            }

            // The voxel grid skips non-finite points itself, so the input isn't copied to drop them.
            voxel_grid_.setInputCloud(input_cloud);
            voxel_grid_.setLeafSize(kLeafSize, kLeafSize, kLeafSize);
            voxel_grid_.filter(*sampled_cloud_);
            if (sampled_cloud_->size() < min_points) {
                throw std::invalid_argument("find_plane needs at least 3 finite points after downsampling");
            }

            // Extract the large planes one after another and keep the one whose inliers' centroid
            // is closest to the sensor, so the table wins over the floor even when the floor
            // has more points. The extracted planes are removed by shrinking the model's index set
            // rather than copying the cloud; the indices stay sorted, so set_difference removes them.
            const auto min_plane_points = std::max<std::size_t>(
                min_points, static_cast<std::size_t>(kMinPlaneFraction * sampled_cloud_->size()));
            remaining_indices_->resize(sampled_cloud_->size());
            std::iota(remaining_indices_->begin(), remaining_indices_->end(), 0);
            plane_model_->setInputCloud(sampled_cloud_);

            Eigen::VectorXf coefficients;
            float closest_distance = std::numeric_limits<float>::infinity();
            for (int extracted = 0; extracted < kMaxPlanes && remaining_indices_->size() >= min_plane_points; ++extracted) {
                plane_model_->setIndices(remaining_indices_);
                if (!ransac_model_->computeModel()) {
                    break;
                }
                ransac_model_->getInliers(plane_inliers_);
                if (plane_inliers_.size() < min_plane_points) {
                    break;
                }

                Eigen::Vector4f centroid;
                pcl::compute3DCentroid(*sampled_cloud_, plane_inliers_, centroid);
                const float distance = centroid.head<3>().norm();
                if (distance < closest_distance) {
                    closest_distance = distance;
                    ransac_model_->getModelCoefficients(coefficients);
                }

                next_indices_->clear();
                std::set_difference(
                    remaining_indices_->begin(), remaining_indices_->end(),
                    plane_inliers_.begin(), plane_inliers_.end(), std::back_inserter(*next_indices_));
                std::swap(remaining_indices_, next_indices_);
            }
            if (coefficients.size() == 0) {
                throw std::runtime_error("RANSAC found no plane in the input cloud");
            }

            // Fitted on the downsampled cloud; the inliers are taken from the full cloud so the
            // voxel grid doesn't shrink the plane's extent.
            const auto collect_inliers = [&](const Eigen::Vector4f & model) {
                inliers.clear();
                for (std::size_t i = 0; i < input_cloud->size(); ++i) {
                    const auto & point = (*input_cloud)[i];
                    if (pcl::isXYZFinite(point) && std::abs(model.dot(point.getVector4fMap())) <= kDistanceThresh) {
                        inliers.push_back(static_cast<pcl::index_t>(i));
                    }
                }
            };
            plane = coefficients.head<4>();
            collect_inliers(plane);

            // RANSAC's plane comes from 3 noisy samples and can be tilted by a few degrees. Refit it
            // by least squares on its inliers; the inlier slab follows the plane, so iterate.
            for (int refit = 0; refit < kRefineIterations && inliers.size() >= min_points; ++refit) {
                Eigen::Matrix3f covariance = Eigen::Matrix3f::Zero();
                Eigen::Vector4f centroid = Eigen::Vector4f::Zero();
                pcl::computeMeanAndCovarianceMatrix(*input_cloud, inliers, covariance, centroid);
                float smallest_eigenvalue = 0.0F;
                Eigen::Vector3f normal = Eigen::Vector3f::Zero();
                pcl::eigen33(covariance, smallest_eigenvalue, normal);
                const float offset =
                    -(normal.x() * centroid.x() + normal.y() * centroid.y() + normal.z() * centroid.z());
                plane = Eigen::Vector4f(normal.x(), normal.y(), normal.z(), offset);
                collect_inliers(plane);
            }
            if (inliers.empty()) {
                throw std::runtime_error("RANSAC plane has no inliers");
            }
            if (plane[3] < 0.0F) {
                plane = -plane;
            }
        }

        void PlaneLimitsFinder::workspace_from_pcl(
            const pcl::PointCloud<pcl::PointXYZ>::ConstPtr & input_cloud, AxisLimitsPcl & workspace_limits)
        {
            Eigen::Vector4f plane;
            pcl::Indices inliers;
            find_plane(input_cloud, plane, inliers);

            Eigen::Array3f min_pt = Eigen::Array3f::Constant(std::numeric_limits<float>::max());
            Eigen::Array3f max_pt = Eigen::Array3f::Constant(std::numeric_limits<float>::lowest());
            for (const auto index : inliers) {
                const auto & point = (*input_cloud)[static_cast<std::size_t>(index)];
                min_pt = min_pt.min(point.getArray3fMap());
                max_pt = max_pt.max(point.getArray3fMap());
            }

            workspace_limits.x_limits = AxisLimits{min_pt.x(), max_pt.x()};
            workspace_limits.y_limits = AxisLimits{min_pt.y(), max_pt.y()};
            workspace_limits.z_limits = AxisLimits{min_pt.z(), max_pt.z()};
        }

    } // namespace plane_limits_finder
} // namespace bcn_perception
