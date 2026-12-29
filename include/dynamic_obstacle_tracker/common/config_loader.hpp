#pragma once

#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "dynamic_obstacle_tracker/common/yaml_config_utils.hpp"
#include "dynamic_obstacle_tracker/detector/dynamic_point_detector.hpp"
#include "dynamic_obstacle_tracker/tracker/obstacle_tracker.hpp"

namespace dynamic_obstacle_tracker {

inline constexpr char kDefaultDynamicCloudTopic[] = "/dynamic_point_detector/dynamic_points";

struct DynamicPointDetectorConfig
{
    std::string                input_cloud_topic    = "deskewed_cloud";
    std::string                dynamic_cloud_topic  = kDefaultDynamicCloudTopic;
    std::string                tracking_frame       = "odom";
    std::string                sensor_frame         = "lidar_link";
    bool                       debug                = false;
    bool                       publish_static_cloud = true;
    double                     tf_timeout           = 0.05;
    DynamicPointDetectorParams detector_params;
    std::vector<std::string>   unknown_keys;
};

class DetectorConfigLoader
{
  public:
    explicit DetectorConfigLoader(std::string config_path) : config_path_(std::move(config_path)) {}

    DynamicPointDetectorConfig load() const
    {
        if (config_path_.empty())
            throw std::invalid_argument("The dynamic point detector config path is empty");

        YAML::Node root;
        try {
            root = YAML::LoadFile(config_path_);
        } catch (const YAML::Exception& exception) {
            throw std::runtime_error("Could not load YAML file '" + config_path_ + "': " + exception.what());
        }

        if (!root || !root.IsMap())
            throw std::runtime_error("The dynamic point detector config must contain a YAML map at its root");

        config_loader_detail::ConfigSection root_section(root);
        auto                                topics   = config_loader_detail::readSection(root_section, "topics");
        auto                                frame    = config_loader_detail::readSection(root_section, "frame");
        auto                                detector = config_loader_detail::readSection(root_section, "detector");
        auto preprocessing                           = config_loader_detail::readSection(detector, "preprocessing");
        auto voxel_map                               = config_loader_detail::readSection(detector, "voxel_map");
        auto hmm_mos                                 = config_loader_detail::readSection(detector, "hmm_mos");

        DynamicPointDetectorConfig config;
        config.input_cloud_topic
                = config_loader_detail::readNonEmptyString(topics, "deskewed_cloud_topic", config.input_cloud_topic);
        config.dynamic_cloud_topic
                = config_loader_detail::readNonEmptyString(topics, "dynamic_cloud_topic", config.dynamic_cloud_topic);
        config.tracking_frame = config_loader_detail::readValue(frame, "tracking_frame", config.tracking_frame);
        config.sensor_frame   = config_loader_detail::readValue(frame, "sensor_frame", config.sensor_frame);
        config.debug          = config_loader_detail::readValue(detector, "debug", config.debug);
        config.publish_static_cloud
                = config_loader_detail::readValue(detector, "publish_static_cloud", config.publish_static_cloud);
        config.tf_timeout = config_loader_detail::readValue(detector, "tf_timeout", config.tf_timeout);

        auto& params         = config.detector_params;
        params.minimum_range = config_loader_detail::readValue(preprocessing, "minimum_range", params.minimum_range);
        params.maximum_range = config_loader_detail::readValue(preprocessing, "maximum_range", params.maximum_range);
        params.remove_ground = config_loader_detail::readValue(preprocessing, "remove_ground", params.remove_ground);
        params.ground_height = config_loader_detail::readValue(preprocessing, "ground_height", params.ground_height);
        params.ground_clearance
                = config_loader_detail::readValue(preprocessing, "ground_clearance", params.ground_clearance);
        params.voxel_size = config_loader_detail::readValue(voxel_map, "voxel_size", params.voxel_size);
        params.voxels_per_block
                = config_loader_detail::readValue(voxel_map, "voxels_per_block", params.voxels_per_block);
        params.active_radius = config_loader_detail::readValue(voxel_map, "active_radius", params.active_radius);
        params.garbage_collection_period = config_loader_detail::readValue(
                voxel_map, "garbage_collection_period", params.garbage_collection_period);
        params.occupancy_sigma  = config_loader_detail::readValue(hmm_mos, "occupancy_sigma", params.occupancy_sigma);
        params.belief_threshold = config_loader_detail::readValue(hmm_mos, "belief_threshold", params.belief_threshold);
        params.transition_epsilon
                = config_loader_detail::readValue(hmm_mos, "transition_epsilon", params.transition_epsilon);
        params.convolution_size = config_loader_detail::readValue(hmm_mos, "convolution_size", params.convolution_size);
        params.local_window_size
                = config_loader_detail::readValue(hmm_mos, "local_window_size", params.local_window_size);
        params.global_window_size
                = config_loader_detail::readValue(hmm_mos, "global_window_size", params.global_window_size);
        params.minimum_otsu_threshold
                = config_loader_detail::readValue(hmm_mos, "minimum_otsu_threshold", params.minimum_otsu_threshold);
        params.dilation_radius_voxels
                = config_loader_detail::readValue(hmm_mos, "dilation_radius_voxels", params.dilation_radius_voxels);
        params.histogram_bins = config_loader_detail::readValue(hmm_mos, "histogram_bins", params.histogram_bins);

        // The tracker reads the remaining keys of the shared file.
        root_section.ignore({"tracker"});
        config.unknown_keys = config_loader_detail::findUnknownKeys(
                {&root_section, &topics, &frame, &detector, &preprocessing, &voxel_map, &hmm_mos});

        return config;
    }

  private:
    std::string config_path_;
};

struct DynamicObstacleTrackerConfig
{
    std::string              dynamic_cloud_topic = kDefaultDynamicCloudTopic;
    std::string              tracking_frame      = "odom";
    bool                     debug               = false;
    ObstacleTrackerParams    tracker_params;
    std::vector<std::string> unknown_keys;
};

class ConfigLoader
{
  public:
    explicit ConfigLoader(std::string config_path) : config_path_(std::move(config_path)) {}

    DynamicObstacleTrackerConfig load() const
    {
        if (config_path_.empty())
            throw std::invalid_argument("The dynamic obstacle tracker config path is empty");

        YAML::Node root;
        try {
            root = YAML::LoadFile(config_path_);
        } catch (const YAML::Exception& exception) {
            throw std::runtime_error("Could not load YAML file '" + config_path_ + "': " + exception.what());
        }

        if (!root || !root.IsMap())
            throw std::runtime_error("The dynamic obstacle tracker config must contain a YAML map at its root");

        config_loader_detail::ConfigSection root_section(root);
        auto                                topics        = config_loader_detail::readSection(root_section, "topics");
        auto                                frame         = config_loader_detail::readSection(root_section, "frame");
        auto                                tracker       = config_loader_detail::readSection(root_section, "tracker");
        auto                                preprocessing = config_loader_detail::readSection(tracker, "preprocessing");
        auto                                clustering    = config_loader_detail::readSection(tracker, "clustering");
        auto                                association   = config_loader_detail::readSection(tracker, "association");
        auto                                tracking      = config_loader_detail::readSection(tracker, "tracking");
        auto                                prediction    = config_loader_detail::readSection(tracker, "prediction");

        DynamicObstacleTrackerConfig config;
        config.dynamic_cloud_topic
                = config_loader_detail::readNonEmptyString(topics, "dynamic_cloud_topic", config.dynamic_cloud_topic);
        config.tracking_frame = config_loader_detail::readValue(frame, "tracking_frame", config.tracking_frame);
        config.debug          = config_loader_detail::readValue(tracker, "debug", config.debug);

        auto& params = config.tracker_params;
        params.tracking_voxel_size
                = config_loader_detail::readValue(preprocessing, "voxel_size", params.tracking_voxel_size);
        params.cluster_tolerance
                = config_loader_detail::readValue(clustering, "cluster_tolerance", params.cluster_tolerance);
        params.min_cluster_size
                = config_loader_detail::readValue(clustering, "min_cluster_size", params.min_cluster_size);
        params.max_cluster_size
                = config_loader_detail::readValue(clustering, "max_cluster_size", params.max_cluster_size);
        params.cluster_bbox_cutoff_size = config_loader_detail::readValue(
                clustering, "cluster_bbox_cutoff_size", params.cluster_bbox_cutoff_size);
        params.centroid_measurement_noise = config_loader_detail::readValue(
                association, "centroid_measurement_noise", params.centroid_measurement_noise);
        params.mahalanobis_gate_squared = config_loader_detail::readValue(
                association, "mahalanobis_gate_squared", params.mahalanobis_gate_squared);
        params.maximum_association_distance = config_loader_detail::readValue(
                association, "maximum_association_distance", params.maximum_association_distance);
        params.use_adaptive_kf = config_loader_detail::readValue(tracking, "use_adaptive_kf", params.use_adaptive_kf);
        params.adaptive_kf_alpha
                = config_loader_detail::readValue(tracking, "adaptive_kf_alpha", params.adaptive_kf_alpha);
        params.time_to_delete_old_obstacles = config_loader_detail::readValue(
                tracking, "time_to_delete_old_obstacles", params.time_to_delete_old_obstacles);
        params.confirmation_hits
                = config_loader_detail::readValue(tracking, "confirmation_hits", params.confirmation_hits);
        params.tentative_max_missed_scans = config_loader_detail::readValue(
                tracking, "tentative_max_missed_scans", params.tentative_max_missed_scans);
        params.max_obstacle_acceleration = config_loader_detail::readValue(
                tracking, "max_obstacle_acceleration", params.max_obstacle_acceleration);
        params.prediction_horizon
                = config_loader_detail::readValue(prediction, "prediction_horizon", params.prediction_horizon);
        params.cutoff_length_threshold = config_loader_detail::readValue(
                prediction, "cutoff_length_threshold", params.cutoff_length_threshold);
        params.min_observations_for_prediction = config_loader_detail::readValue(
                prediction, "min_observations_for_prediction", params.min_observations_for_prediction);
        params.max_obstacle_velocity
                = config_loader_detail::readValue(prediction, "max_obstacle_velocity", params.max_obstacle_velocity);

        // The detector reads the remaining keys of the shared file.
        root_section.ignore({"detector"});
        topics.ignore({"deskewed_cloud_topic"});
        frame.ignore({"sensor_frame"});
        config.unknown_keys = config_loader_detail::findUnknownKeys(
                {&root_section,
                 &topics,
                 &frame,
                 &tracker,
                 &preprocessing,
                 &clustering,
                 &association,
                 &tracking,
                 &prediction});

        return config;
    }

  private:
    std::string config_path_;
};

} // namespace dynamic_obstacle_tracker
