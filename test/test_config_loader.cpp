#include <gtest/gtest.h>

#include <cstdio>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "dynamic_obstacle_tracker/common/config_loader.hpp"

namespace dynamic_obstacle_tracker {
namespace {

using Keys = std::vector<std::string>;

class ConfigLoaderTest : public testing::Test
{
  protected:
    void TearDown() override { std::remove(path_.c_str()); }

    const std::string& write(const std::string& yaml)
    {
        std::ofstream(path_) << yaml;
        return path_;
    }

  private:
    std::string path_ = testing::TempDir() + "test_config_loader.yaml";
};

TEST_F(ConfigLoaderTest, DefaultConfigHasNoUnknownKeys)
{
    EXPECT_EQ(DetectorConfigLoader(DEFAULT_CONFIG_PATH).load().unknown_keys, Keys{});
    EXPECT_EQ(ConfigLoader(DEFAULT_CONFIG_PATH).load().unknown_keys, Keys{});
}

TEST_F(ConfigLoaderTest, ReportsUnknownKeysOnlyToTheNodeThatOwnsThem)
{
    const std::string& path = write(R"(
detector:
  voxel_map:
    voxel_sise: 0.5
tracker:
  tracking:
    confirmation_hits: 7
    max_history_size: 30
)");

    const auto detector = DetectorConfigLoader(path).load();
    EXPECT_EQ(detector.unknown_keys, Keys{"detector.voxel_map.voxel_sise"});
    EXPECT_EQ(detector.detector_params.voxel_size, DynamicPointDetectorParams{}.voxel_size);

    const auto tracker = ConfigLoader(path).load();
    EXPECT_EQ(tracker.unknown_keys, Keys{"tracker.tracking.max_history_size"});
    EXPECT_EQ(tracker.tracker_params.confirmation_hits, 7);
}

TEST_F(ConfigLoaderTest, ReportsUnknownSections)
{
    const std::string& path = write("traker:\n  debug: true\n");
    EXPECT_EQ(DetectorConfigLoader(path).load().unknown_keys, Keys{"traker"});
    EXPECT_EQ(ConfigLoader(path).load().unknown_keys, Keys{"traker"});
}

TEST_F(ConfigLoaderTest, InvalidValueErrorNamesTheFullKey)
{
    const std::string& path = write("tracker:\n  clustering:\n    min_cluster_size: many\n");
    try {
        ConfigLoader(path).load();
        FAIL() << "Expected an exception";
    } catch (const std::runtime_error& error) {
        EXPECT_NE(std::string(error.what()).find("tracker.clustering.min_cluster_size"), std::string::npos);
    }
}

} // namespace
} // namespace dynamic_obstacle_tracker
