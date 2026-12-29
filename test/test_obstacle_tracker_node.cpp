#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <random>
#include <rclcpp/rclcpp.hpp>
#include <set>
#include <vector>

#include "dynamic_obstacle_tracker/common/utils.hpp"
#include "dynamic_obstacle_tracker/msg/dynamic_obstacle_trajectory_array.hpp"
#include "dynamic_obstacle_tracker/ros2/dynamic_obstacle_tracker_node.hpp"

namespace dynamic_obstacle_tracker {
namespace {

using TrajectoryArray = msg::DynamicObstacleTrajectoryArray;

class TrackerNodeTest : public testing::Test
{
  protected:
    static void SetUpTestSuite() { rclcpp::init(0, nullptr); }

    static void TearDownTestSuite() { rclcpp::shutdown(); }

    void SetUp() override
    {
        rclcpp::NodeOptions options;
        options.arguments({"--ros-args", "-r", "__ns:=/tracker_node_test"});
        options.parameter_overrides(
                {{"config_file", DEFAULT_CONFIG_PATH}, {"input_cloud_topic", "/tracker_node_test/cloud"}});
        tracker_ = std::make_shared<DynamicObstacleTrackerNode>(options);
        probe_   = std::make_shared<rclcpp::Node>("probe");
        cloud_pub_
                = probe_->create_publisher<sensor_msgs::msg::PointCloud2>("/tracker_node_test/cloud", rclcpp::QoS(5));
        // Depth 1: one message has to carry every obstacle of a scan.
        trajectory_sub_ = probe_->create_subscription<TrajectoryArray>(
                "/tracker_node_test/obstacle_predicted_trajs",
                rclcpp::QoS(1),
                [this](TrajectoryArray::ConstSharedPtr message) { received_.push_back(std::move(message)); });
        executor_.add_node(tracker_);
        executor_.add_node(probe_);
        ASSERT_TRUE(spinUntil([this] {
            return cloud_pub_->get_subscription_count() > 0 && trajectory_sub_->get_publisher_count() > 0;
        }));
    }

    template <typename Predicate>
    bool spinUntil(Predicate predicate)
    {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (!predicate()) {
            if (std::chrono::steady_clock::now() > deadline)
                return false;
            executor_.spin_once(std::chrono::milliseconds(10));
        }
        return true;
    }

    // Publishes a cloud with obstacles 4 m apart, moving along x at the given speed, and waits for its result.
    TrajectoryArray::ConstSharedPtr process(int obstacle_count, double speed, std::int64_t time_ms)
    {
        constexpr int                         kPoints = 60;
        std::uniform_real_distribution<float> uniform(-0.25F, 0.25F);
        const auto                            x = static_cast<float>(speed * 1e-3 * static_cast<double>(time_ms));
        cilantro::PointCloud3f                cloud;
        cloud.points.resize(3, obstacle_count * kPoints);
        for (Eigen::Index i = 0; i < cloud.points.cols(); ++i) {
            const auto y = 4.0F * static_cast<float>(i / kPoints);
            cloud.points.col(i)
                    = Eigen::Vector3f(x + uniform(generator_), y + uniform(generator_), 1.0F + uniform(generator_));
        }

        std_msgs::msg::Header header;
        header.frame_id = "odom";
        header.stamp    = rclcpp::Time((1000 + time_ms) * 1000000);
        received_.clear();
        cloud_pub_->publish(cilantroToPointCloud2(cloud, header));
        if (!spinUntil([this] { return !received_.empty(); }))
            return nullptr;
        EXPECT_EQ(received_.size(), 1U);
        EXPECT_EQ(received_.front()->header, header);
        return received_.front();
    }

    std::mt19937                                                generator_{1};
    std::vector<TrajectoryArray::ConstSharedPtr>                received_;
    std::shared_ptr<DynamicObstacleTrackerNode>                 tracker_;
    rclcpp::Node::SharedPtr                                     probe_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
    rclcpp::Subscription<TrajectoryArray>::SharedPtr            trajectory_sub_;
    rclcpp::executors::SingleThreadedExecutor                   executor_;
};

TEST_F(TrackerNodeTest, PublishesEveryObstacleOfAScanInOneMessage)
{
    constexpr int                   kObstacles = 15;
    TrajectoryArray::ConstSharedPtr message;
    for (int scan = 0; scan < 10; ++scan) {
        message = process(kObstacles, 1.0, 100 * scan);
        ASSERT_NE(message, nullptr) << "scan " << scan;
    }

    ASSERT_EQ(message->obstacles.size(), static_cast<std::size_t>(kObstacles));
    std::set<int> ids;
    for (const auto& obstacle : message->obstacles) {
        ids.insert(obstacle.id);
        EXPECT_EQ(obstacle.header, message->header);
    }
    EXPECT_EQ(ids.size(), static_cast<std::size_t>(kObstacles));

    // Every track has expired by the next cloud, which must still produce a message.
    message = process(0, 0.0, 2000);
    ASSERT_NE(message, nullptr);
    EXPECT_TRUE(message->obstacles.empty());
}

} // namespace
} // namespace dynamic_obstacle_tracker
