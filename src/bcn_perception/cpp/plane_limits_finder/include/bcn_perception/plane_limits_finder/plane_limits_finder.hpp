#pragma once

#include <memory>

#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/sample_consensus/ransac.h>
#include <pcl/sample_consensus/sac_model_plane.h>

#include "bcn_perception/common/common.hpp"

namespace bcn_perception
{
    namespace plane_limits_finder
    {
        class PlaneLimitsFinder
        {
            public:
                PlaneLimitsFinder();

                PlaneLimitsFinder(const PlaneLimitsFinder & other);

                PlaneLimitsFinder & operator=(const PlaneLimitsFinder & other);

                ~PlaneLimitsFinder();

                /**
                 * @brief Finds the plane closest to the sensor (the cloud's origin) among the large planes.
                 * @details Non-finite points are skipped unless the cloud claims is_dense, as PCL does.
                 * @param input_cloud Cloud in a frame whose origin is the sensor.
                 * @param[out] plane n·p + d = 0, unit n pointing to the sensor side (d >= 0).
                 * @param[out] inliers Indices in input_cloud of the finite points within kDistanceThresh.
                 * @throws std::invalid_argument if fewer than 3 finite points remain after downsampling.
                 * @throws std::runtime_error if no plane is found.
                 */
                void find_plane(
                    const pcl::PointCloud<pcl::PointXYZ>::ConstPtr & input_cloud, Eigen::Vector4f & plane,
                    pcl::Indices & inliers);

                /**
                 * @brief x/y/z limits of the inliers of find_plane(), in the cloud's frame.
                 * @throws std::invalid_argument, std::runtime_error as find_plane().
                 */
                void workspace_from_pcl(
                    const pcl::PointCloud<pcl::PointXYZ>::ConstPtr & input_cloud,
                    AxisLimitsPcl & workspace_limits);

            private:
                pcl::SampleConsensusModelPlane<pcl::PointXYZ>::Ptr plane_model_;
                pcl::RandomSampleConsensus<pcl::PointXYZ>::Ptr ransac_model_;

                // Scratch buffers reused between calls, so repeated calls don't reallocate.
                pcl::VoxelGrid<pcl::PointXYZ> voxel_grid_;
                pcl::PointCloud<pcl::PointXYZ>::Ptr sampled_cloud_ =
                    std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
                pcl::IndicesPtr remaining_indices_ = std::make_shared<pcl::Indices>();
                pcl::IndicesPtr next_indices_ = std::make_shared<pcl::Indices>();
                pcl::Indices plane_inliers_;

                static constexpr double kDistanceThresh = 0.01;
                static constexpr double kProbability = 0.99;
                static constexpr int kMaxIterations = 1000;
                static constexpr float kLeafSize = 0.01F;
                // Planes are extracted one after another (at most kMaxPlanes); a plane is a candidate
                // only if it holds at least kMinPlaneFraction of the downsampled cloud.
                static constexpr int kMaxPlanes = 5;
                static constexpr double kMinPlaneFraction = 0.05;
                static constexpr int kRefineIterations = 5; ///< Least-squares refits of the chosen plane.

                void init_models(const pcl::PointCloud<pcl::PointXYZ>::ConstPtr & cloud);
        };
    } // namespace plane_limits_finder
} // namespace bcn_perception
