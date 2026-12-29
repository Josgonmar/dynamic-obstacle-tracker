#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <random>
#include <stdexcept>
#include <vector>

#include "dynamic_obstacle_tracker/detector/dynamic_point_detector.hpp"

namespace dynamic_obstacle_tracker {
namespace {

constexpr double kPi         = 3.14159265358979323846;
constexpr double kScanPeriod = 0.1;

struct Box
{
    Eigen::Vector3d lower;
    Eigen::Vector3d upper;

    bool contains(const Eigen::Vector3d& point, double margin) const
    {
        return (point.array() > lower.array() - margin).all() && (point.array() < upper.array() + margin).all();
    }
};

Box personAt(double x, double y)
{
    return {{x, y - 0.25, 0.0}, {x + 0.4, y + 0.25, 1.7}};
}

double intersect(const Eigen::Vector3d& origin, const Eigen::Vector3d& direction, const Box& box)
{
    double entry = 0.0;
    double exit  = std::numeric_limits<double>::infinity();
    for (int axis = 0; axis < 3; ++axis) {
        const double first  = (box.lower[axis] - origin[axis]) / direction[axis];
        const double second = (box.upper[axis] - origin[axis]) / direction[axis];
        entry               = std::max(entry, std::min(first, second));
        exit                = std::min(exit, std::max(first, second));
    }
    return entry <= exit ? entry : std::numeric_limits<double>::infinity();
}

// A 64 x 1024 LiDAR above flat ground, facing a 12 m tall wall in the plane x = wall_x.
class Simulator
{
  public:
    explicit Simulator(double wall_x) : wall_x_(wall_x) {}

    cilantro::PointCloud3f scan(const Eigen::Vector3d& origin, const std::optional<Box>& object)
    {
        std::vector<Eigen::Vector3f> points;
        for (int ring = 0; ring < 64; ++ring) {
            for (int column = 0; column < 1024; ++column) {
                const double          elevation = (-22.5 + 45.0 * ring / 63.0) * kPi / 180.0;
                const double          azimuth   = 2.0 * kPi * (column + 0.5) / 1024.0;
                const Eigen::Vector3d direction(
                        std::cos(elevation) * std::cos(azimuth),
                        std::cos(elevation) * std::sin(azimuth),
                        std::sin(elevation));

                double range = std::numeric_limits<double>::infinity();
                if (direction.z() < 0.0)
                    range = -origin.z() / direction.z();
                if (direction.x() > 0.0) {
                    const double wall_range = (wall_x_ - origin.x()) / direction.x();
                    if (origin.z() + wall_range * direction.z() < 12.0)
                        range = std::min(range, wall_range);
                }
                if (object)
                    range = std::min(range, intersect(origin, direction, *object));
                if (range > 120.0)
                    continue;
                points.push_back((origin + (range + noise_(generator_)) * direction).cast<float>());
            }
        }

        cilantro::PointCloud3f cloud;
        cloud.points.resize(3, static_cast<Eigen::Index>(points.size()));
        for (std::size_t i = 0; i < points.size(); ++i) cloud.points.col(static_cast<Eigen::Index>(i)) = points[i];
        return cloud;
    }

  private:
    double                           wall_x_;
    std::mt19937                     generator_{1};
    std::normal_distribution<double> noise_{0.0, 0.01};
};

// Matches config/default.yaml.
DynamicPointDetectorParams makeParams()
{
    DynamicPointDetectorParams params;
    params.voxel_size        = 0.25;
    params.minimum_range     = 2.0;
    params.maximum_range     = 20.0;
    params.occupancy_sigma   = 0.25;
    params.local_window_size = 5;
    params.active_radius     = 50.0;
    return params;
}

struct Score
{
    std::size_t object_points   = 0;
    std::size_t detected_points = 0;
    std::size_t false_points    = 0;

    double recall() const { return static_cast<double>(detected_points) / static_cast<double>(object_points); }
};

// Observes the empty scene for 15 scans, then a person crosses it at 1 m/s, 8 m in front of the sensor.
Score runCrossingPerson(double wall_x)
{
    DynamicPointDetector  detector(makeParams());
    Simulator             simulator(wall_x);
    const Eigen::Vector3d origin(0.0, 0.0, 1.5);
    Score                 score;
    for (int scan = 0; scan < 35; ++scan) {
        std::optional<Box> person;
        if (scan >= 15)
            person = personAt(8.0, -1.0 + kScanPeriod * (scan - 15));

        const auto cloud  = simulator.scan(origin, person);
        const auto result = detector.update(cloud, origin, 1.0 + kScanPeriod * scan, false);
        if (scan < 23)
            continue; // Let the temporal window fill.

        for (Eigen::Index i = 0; i < cloud.points.cols(); ++i)
            score.object_points += person->contains(cloud.points.col(i).cast<double>(), 0.05);
        for (Eigen::Index i = 0; i < result.dynamic_points.points.cols(); ++i) {
            if (person->contains(result.dynamic_points.points.col(i).cast<double>(), 0.05))
                ++score.detected_points;
            else
                ++score.false_points;
        }
    }
    return score;
}

TEST(DynamicPointDetector, DetectsMotionInFrontOfBackgroundWithinRange)
{
    const Score score = runCrossingPerson(15.0);
    EXPECT_GT(score.recall(), 0.6);
    EXPECT_LT(score.false_points, score.detected_points / 10);
}

TEST(DynamicPointDetector, DetectsMotionInFrontOfBackgroundBeyondRange)
{
    const Score score = runCrossingPerson(30.0);
    EXPECT_GT(score.recall(), 0.6);
    EXPECT_LT(score.false_points, score.detected_points / 10);
}

// Surfaces crossing the range boundary must not look like free space that became occupied.
TEST(DynamicPointDetector, StaticSurfacesEnteringRangeAreNotDynamic)
{
    DynamicPointDetector detector(makeParams());
    Simulator            simulator(22.0);
    std::size_t          accepted_points = 0;
    std::size_t          dynamic_points  = 0;
    for (int scan = 0; scan < 50; ++scan) {
        const Eigen::Vector3d origin(kScanPeriod * scan, 0.0, 1.5);
        const auto            result
                = detector.update(simulator.scan(origin, std::nullopt), origin, 1.0 + kScanPeriod * scan, false);
        accepted_points += result.accepted_point_count;
        dynamic_points += static_cast<std::size_t>(result.dynamic_points.points.cols());
    }
    EXPECT_LT(static_cast<double>(dynamic_points), 0.001 * static_cast<double>(accepted_points));
}

TEST(DynamicPointDetector, NeverOutputsPointsBeyondMaximumRange)
{
    DynamicPointDetector  detector(makeParams());
    Simulator             simulator(30.0);
    const Eigen::Vector3d origin(0.0, 0.0, 1.5);
    const auto            result = detector.update(simulator.scan(origin, std::nullopt), origin, 1.0, true);
    ASSERT_GT(result.static_points.points.cols(), 0);
    EXPECT_LT(result.accepted_point_count, result.input_point_count);
    for (Eigen::Index i = 0; i < result.static_points.points.cols(); ++i)
        ASSERT_LE((result.static_points.points.col(i).cast<double>() - origin).norm(), 20.0 + 1e-3);
}

TEST(DynamicPointDetector, RejectsActiveRadiusBelowMaximumRange)
{
    auto params          = makeParams();
    params.active_radius = params.maximum_range;
    EXPECT_NO_THROW(DynamicPointDetector{params});
    params.active_radius = params.maximum_range - 1.0;
    EXPECT_THROW(DynamicPointDetector{params}, std::invalid_argument);
}

} // namespace
} // namespace dynamic_obstacle_tracker
