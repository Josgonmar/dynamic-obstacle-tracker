#include "dynamic_obstacle_tracker/detector/dynamic_point_detector.hpp"

#include <chrono>
#include <cmath>
#include <stdexcept>
#include <utility>
#include <vector>

namespace dynamic_obstacle_tracker {
namespace {

using SteadyClock = std::chrono::steady_clock;

double elapsedMilliseconds(const SteadyClock::time_point& start, const SteadyClock::time_point& end)
{
    return std::chrono::duration<double, std::milli>(end - start).count();
}

struct AcceptedPoint
{
    Eigen::Index point_index;
    VoxelIndex   voxel;
};

TemporalVoxelMapParams makeTemporalVoxelMapParams(const DynamicPointDetectorParams& params)
{
    TemporalVoxelMapParams map_params;
    map_params.voxel_size                = params.voxel_size;
    map_params.voxels_per_block          = params.voxels_per_block;
    map_params.occupancy_sigma           = params.occupancy_sigma;
    map_params.belief_threshold          = params.belief_threshold;
    map_params.transition_epsilon        = params.transition_epsilon;
    map_params.convolution_size          = params.convolution_size;
    map_params.local_window_size         = params.local_window_size;
    map_params.global_window_size        = params.global_window_size;
    map_params.minimum_otsu_threshold    = params.minimum_otsu_threshold;
    map_params.dilation_radius_voxels    = params.dilation_radius_voxels;
    map_params.histogram_bins            = params.histogram_bins;
    map_params.active_radius             = params.active_radius;
    map_params.garbage_collection_period = params.garbage_collection_period;
    return map_params;
}

void validatePreprocessingParams(const DynamicPointDetectorParams& params)
{
    if (!std::isfinite(params.minimum_range) || params.minimum_range < 0.0)
        throw std::invalid_argument("minimum_range must be finite and non-negative");
    if (!std::isfinite(params.maximum_range) || params.maximum_range <= params.minimum_range)
        throw std::invalid_argument("maximum_range must be finite and greater than minimum_range");
    if (params.active_radius < params.maximum_range)
        throw std::invalid_argument("active_radius must be at least maximum_range");
}

} // namespace

DynamicPointDetector::DynamicPointDetector(const DynamicPointDetectorParams& params) :
        params_(params),
        voxel_map_(makeTemporalVoxelMapParams(params))
{
    validatePreprocessingParams(params_);
}

DynamicPointDetectionResult DynamicPointDetector::update(
        const cilantro::PointCloud3f& cloud,
        const Eigen::Vector3d&        sensor_origin,
        double                        timestamp_sec,
        bool                          collect_static_points)
{
    const auto total_start = SteadyClock::now();

    if (!sensor_origin.allFinite())
        throw std::invalid_argument("sensor_origin contains a non-finite value");
    if (!std::isfinite(timestamp_sec) || timestamp_sec <= 0.0)
        throw std::invalid_argument("timestamp_sec must be finite and positive");

    DynamicPointDetectionResult result;
    result.input_point_count = cloud.size();

    std::vector<AcceptedPoint> accepted_points;
    accepted_points.reserve(cloud.size());

    VoxelHitMap hit_evidence;
    VoxelHitMap free_space_rays;

    const double minimum_range_squared = params_.minimum_range * params_.minimum_range;
    const double maximum_range_squared = params_.maximum_range * params_.maximum_range;

    for (Eigen::Index point_index = 0; point_index < cloud.points.cols(); ++point_index) {
        const Eigen::Vector3f point = cloud.points.col(point_index);
        if (!point.allFinite())
            continue;
        if (params_.remove_ground && point.z() <= params_.ground_height + params_.ground_clearance)
            continue;

        const Eigen::Vector3d position      = point.cast<double>();
        const double          range_squared = (position - sensor_origin).squaredNorm();
        if (range_squared < minimum_range_squared)
            continue;
        if (range_squared > maximum_range_squared) {
            const Eigen::Vector3d clipped
                    = sensor_origin + (position - sensor_origin) * (params_.maximum_range / std::sqrt(range_squared));
            free_space_rays.try_emplace(voxel_map_.worldToVoxel(clipped), VoxelHitEvidence{clipped, 1});
            continue;
        }

        const VoxelIndex endpoint = voxel_map_.worldToVoxel(position);
        accepted_points.push_back({point_index, endpoint});
        auto [hit, inserted] = hit_evidence.try_emplace(endpoint, VoxelHitEvidence{position, 0});
        static_cast<void>(inserted);
        ++hit->second.point_count;
    }

    result.accepted_point_count  = accepted_points.size();
    const auto preprocessing_end = SteadyClock::now();

    const TemporalVoxelMapUpdateResult map_result
            = voxel_map_.update(hit_evidence, free_space_rays, sensor_origin, timestamp_sec);
    const auto map_update_end = SteadyClock::now();

    result.dynamic_points.points.resize(3, static_cast<Eigen::Index>(accepted_points.size()));
    if (collect_static_points)
        result.static_points.points.resize(3, static_cast<Eigen::Index>(accepted_points.size()));
    Eigen::Index dynamic_point_count = 0;
    Eigen::Index static_point_count  = 0;
    for (const auto& accepted : accepted_points) {
        if (map_result.dynamic_voxels.find(accepted.voxel) != map_result.dynamic_voxels.end()) {
            result.dynamic_points.points.col(dynamic_point_count++) = cloud.points.col(accepted.point_index);
        } else if (collect_static_points) {
            result.static_points.points.col(static_point_count++) = cloud.points.col(accepted.point_index);
        }
    }
    result.dynamic_points.points.conservativeResize(Eigen::NoChange, dynamic_point_count);
    if (collect_static_points)
        result.static_points.points.conservativeResize(Eigen::NoChange, static_point_count);

    result.state_change_voxel_count = map_result.state_change_voxel_count;
    result.dynamic_voxel_count      = map_result.dynamic_voxels.size();
    result.allocated_block_count    = map_result.allocated_block_count;
    result.removed_block_count      = map_result.removed_block_count;
    result.otsu_threshold           = map_result.otsu_threshold;
    const auto total_end            = SteadyClock::now();

    result.timings.preprocessing_ms   = elapsedMilliseconds(total_start, preprocessing_end);
    result.timings.map_update_ms      = elapsedMilliseconds(preprocessing_end, map_update_end);
    result.timings.output_assembly_ms = elapsedMilliseconds(map_update_end, total_end);
    result.timings.total_ms           = elapsedMilliseconds(total_start, total_end);
    result.timings.voxel_map          = map_result.timings;
    return result;
}

} // namespace dynamic_obstacle_tracker
