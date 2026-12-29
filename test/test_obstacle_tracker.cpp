#include <gtest/gtest.h>

#include <random>
#include <rclcpp/logger.hpp>
#include <vector>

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

// Synthetic 0.4 x 0.4 x 1.7 m obstacles whose measured position jitters by a few centimetres.
class ObstacleSimulator
{
  public:
    cilantro::PointCloud3f cloud(const std::vector<Eigen::Vector3d>& centers)
    {
        constexpr int          kPoints = 200;
        cilantro::PointCloud3f cloud;
        cloud.points.resize(3, static_cast<Eigen::Index>(centers.size()) * kPoints);
        Eigen::Index column = 0;
        for (const auto& center : centers) {
            const Eigen::Vector3d measured
                    = center + Eigen::Vector3d(jitter_(generator_), jitter_(generator_), jitter_(generator_));
            for (int i = 0; i < kPoints; ++i) {
                const Eigen::Vector3d offset(
                        0.4 * uniform_(generator_), 0.4 * uniform_(generator_), 1.7 * uniform_(generator_));
                cloud.points.col(column++) = (measured + offset).cast<float>();
            }
        }
        return cloud;
    }

  private:
    std::mt19937                           generator_{1};
    std::uniform_real_distribution<double> uniform_{-0.5, 0.5};
    std::normal_distribution<double>       jitter_{0.0, 0.03};
};

// Zero when no prediction is published.
double publishedVelocityX(const TrackingResult& result)
{
    return result.trajectories.empty() ? 0.0 : result.trajectories.front().pwp.coeff_x.front().c;
}

class ScanRate : public testing::TestWithParam<double>
{
};

TEST_P(ScanRate, FollowsAStopWithoutPredictingReverseMotion)
{
    const double      period = 1.0 / GetParam();
    ObstacleTracker   tracker(defaultParams(), rclcpp::get_logger("test_obstacle_tracker"));
    ObstacleSimulator simulator;
    double            x = 0.0;
    for (int scan = 0; scan * period < 7.0; ++scan) {
        const double time     = scan * period;
        const bool   moving   = time < 4.0;
        const double velocity = publishedVelocityX(tracker.update(simulator.cloud({{x, 5.0, 1.0}}), 1.0 + time));
        if (time > 1.5 && moving) {
            EXPECT_NEAR(velocity, 1.5, 0.3) << "t=" << time;
        }
        if (!moving) {
            EXPECT_GT(velocity, -0.3) << "t=" << time;
        }
        if (time > 5.5) {
            EXPECT_NEAR(velocity, 0.0, 0.3) << "t=" << time;
        }
        if (moving)
            x += 1.5 * period;
    }
}

INSTANTIATE_TEST_SUITE_P(Rates, ScanRate, testing::Values(10.0, 20.0));

class ObstacleSpeed : public testing::TestWithParam<double>
{
};

TEST_P(ObstacleSpeed, IsTrackedAndPublishedCorrectly)
{
    ObstacleTracker   tracker(defaultParams(), rclcpp::get_logger("test_obstacle_tracker"));
    ObstacleSimulator simulator;
    TrackingResult    result;
    for (int scan = 0; scan < 15; ++scan) {
        result = tracker.update(simulator.cloud({{0.1 * GetParam() * scan, 5.0, 1.0}}), 1.0 + 0.1 * scan);
        EXPECT_EQ(result.active_track_count, 1U) << "scan " << scan;
    }
    ASSERT_EQ(result.trajectories.size(), 1U);
    EXPECT_NEAR(publishedVelocityX(result), GetParam(), 0.4);
}

INSTANTIATE_TEST_SUITE_P(Speeds, ObstacleSpeed, testing::Values(1.0, 4.0, 7.0));

TEST(ObstacleTracker, SeparatesPeopleWalkingSideBySide)
{
    ObstacleTracker   tracker(defaultParams(), rclcpp::get_logger("test_obstacle_tracker"));
    ObstacleSimulator simulator;
    TrackingResult    result;
    for (int scan = 0; scan < 15; ++scan) {
        const double x = 0.13 * scan;
        result = tracker.update(simulator.cloud({{x, 4.0, 1.0}, {x, 5.0, 1.0}, {x, 6.0, 1.0}}), 1.0 + 0.1 * scan);
    }
    EXPECT_EQ(result.trajectories.size(), 3U);
}

// Coasting for 0.2 s must add the same uncertainty whether or not an empty scan arrives in between.
TEST(ObstacleTracker, UncertaintyGrowthDoesNotDependOnScanCount)
{
    const auto coastedVariance = [](const std::vector<double>& empty_scan_times) {
        ObstacleTracker   tracker(defaultParams(), rclcpp::get_logger("test_obstacle_tracker"));
        ObstacleSimulator simulator;
        TrackingResult    result;
        for (int scan = 0; scan < 10; ++scan)
            result = tracker.update(simulator.cloud({{0.1 * scan, 5.0, 1.0}}), 1.0 + 0.1 * scan);
        for (const double time : empty_scan_times) result = tracker.update(cilantro::PointCloud3f(), 1.9 + time);
        return result.trajectories.empty() ? 0.0 : static_cast<double>(result.trajectories.front().ekf_cov_p.at(0));
    };
    const double single_step = coastedVariance({0.2});
    ASSERT_GT(single_step, 0.0);
    EXPECT_NEAR(coastedVariance({0.05, 0.1, 0.15, 0.2}), single_step, 0.05 * single_step);
}

TEST(ObstacleTracker, PredictsFromTheConfiguredObservationCount)
{
    auto params                            = defaultParams();
    params.min_observations_for_prediction = 40;
    ObstacleTracker   tracker(params, rclcpp::get_logger("test_obstacle_tracker"));
    ObstacleSimulator simulator;
    for (int observation = 1; observation <= 45; ++observation) {
        const auto cloud  = simulator.cloud({{0.1 * observation, 5.0, 1.0}});
        const auto result = tracker.update(cloud, 1.0 + 0.1 * observation);
        EXPECT_EQ(result.trajectories.size(), observation < 40 ? 0U : 1U) << "observation " << observation;
    }
}

TEST(ObstacleTracker, MarkersExpire)
{
    const TrackingResult result = trackBox(defaultParams(), 200, 0.5, 1.7);
    ASSERT_FALSE(result.bbox_markers.markers.empty());
    ASSERT_FALSE(result.prediction_markers.markers.empty());
    for (const auto* markers : {&result.bbox_markers, &result.prediction_markers}) {
        for (const auto& marker : markers->markers) EXPECT_GT(rclcpp::Duration(marker.lifetime).seconds(), 0.0);
    }
}

} // namespace
} // namespace dynamic_obstacle_tracker
