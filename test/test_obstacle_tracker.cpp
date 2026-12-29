#include <gtest/gtest.h>

#include <random>
#include <rclcpp/logger.hpp>

#include "dynamic_obstacle_tracker/common/config_loader.hpp"
#include "dynamic_obstacle_tracker/tracker/obstacle_tracker.hpp"

namespace dynamic_obstacle_tracker {
namespace {

ObstacleTrackerParams defaultParams()
{
    auto params     = ConfigLoader(DEFAULT_CONFIG_PATH).load().tracker_params;
    params.frame_id = "odom";
    return params;
}

// Uniformly samples the sensor-facing side of a box moving along y at 1 m/s, 5 m in front of the sensor.
TrackingResult trackBox(const ObstacleTrackerParams& params, int point_count, double width, double height)
{
    ObstacleTracker                       tracker(params, rclcpp::get_logger("test_obstacle_tracker"));
    std::mt19937                          generator(1);
    std::uniform_real_distribution<float> uniform(-0.5F, 0.5F);
    TrackingResult                        result;
    for (int scan = 0; scan < 10; ++scan) {
        cilantro::PointCloud3f cloud;
        cloud.points.resize(3, point_count);
        for (int i = 0; i < point_count; ++i) {
            cloud.points.col(i) = Eigen::Vector3f(
                    5.0F + 0.02F * uniform(generator),
                    0.1F * static_cast<float>(scan) + static_cast<float>(width) * uniform(generator),
                    1.0F + static_cast<float>(height) * uniform(generator));
        }
        result = tracker.update(cloud, 1.0 + 0.1 * scan);
    }
    return result;
}

class DefaultConfigPointDensity : public testing::TestWithParam<int>
{
};

// A close person returns many more points than a distant one; both must be tracked with the shipped configuration.
TEST_P(DefaultConfigPointDensity, TracksPerson)
{
    const TrackingResult result = trackBox(defaultParams(), GetParam(), 0.5, 1.7);
    EXPECT_EQ(result.accepted_cluster_count, 1U);
    EXPECT_EQ(result.oversized_cluster_count, 0U);
    ASSERT_EQ(result.trajectories.size(), 1U);
    EXPECT_NEAR(result.trajectories.front().pos.x, 5.0, 0.1);
}

INSTANTIATE_TEST_SUITE_P(PointCounts, DefaultConfigPointDensity, testing::Values(30, 190, 210, 2000, 6000));

TEST(ObstacleTracker, DefaultConfigTracksSmallObject)
{
    const TrackingResult result = trackBox(defaultParams(), 100, 0.4, 0.4);
    EXPECT_EQ(result.accepted_cluster_count, 1U);
    EXPECT_EQ(result.trajectories.size(), 1U);
}

TEST(ObstacleTracker, ReportsClustersWithTooManyPoints)
{
    auto params                 = defaultParams();
    params.tracking_voxel_size  = 0.0;
    params.max_cluster_size     = 200;
    const TrackingResult result = trackBox(params, 201, 0.5, 1.7);
    EXPECT_EQ(result.accepted_cluster_count, 0U);
    EXPECT_EQ(result.oversized_cluster_count, 1U);
    EXPECT_EQ(trackBox(params, 200, 0.5, 1.7).accepted_cluster_count, 1U);
}

TEST(ObstacleTracker, ReportsClustersWithTooLargeBoundingBox)
{
    const TrackingResult result = trackBox(defaultParams(), 1000, 3.0, 1.7);
    EXPECT_EQ(result.accepted_cluster_count, 0U);
    EXPECT_EQ(result.oversized_bbox_count, 1U);
}

} // namespace
} // namespace dynamic_obstacle_tracker
