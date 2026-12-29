#include "dynamic_obstacle_tracker/tracker/obstacle_tracker.hpp"

#include <algorithm>
#include <chrono>
#include <cilantro/clustering/connected_component_extraction.hpp>
#include <cilantro/core/grid_downsampler.hpp>
#include <cmath>
#include <cstdlib>
#include <geometry_msgs/msg/point.hpp>
#include <limits>
#include <stdexcept>

#include "dynamic_obstacle_tracker/tracker/data_association.hpp"

namespace dynamic_obstacle_tracker {
namespace {

using SteadyClock = std::chrono::steady_clock;

double elapsedMilliseconds(const SteadyClock::time_point& start, const SteadyClock::time_point& end)
{
    return std::chrono::duration<double, std::milli>(end - start).count();
}

// Position and velocity.
constexpr int kStateSize = 6;

// Process noise covariances are expressed per this period and scaled to the actual one, so tuning does not depend on
// the LiDAR rate or on dropped scans.
constexpr double kNoisePeriod = 0.1;

} // namespace

msg::PiecewisePolynomial3 convertPiecewisePolynomialMessage(const PiecewisePolynomial& pwp)
{
    msg::PiecewisePolynomial3 pwp_msg;
    pwp_msg.times = pwp.times;

    for (const auto& coefficients : pwp.coeff_x) {
        msg::Polynomial3 coefficient;
        coefficient.a = coefficients(0);
        coefficient.b = coefficients(1);
        coefficient.c = coefficients(2);
        coefficient.d = coefficients(3);
        pwp_msg.coeff_x.push_back(coefficient);
    }
    for (const auto& coefficients : pwp.coeff_y) {
        msg::Polynomial3 coefficient;
        coefficient.a = coefficients(0);
        coefficient.b = coefficients(1);
        coefficient.c = coefficients(2);
        coefficient.d = coefficients(3);
        pwp_msg.coeff_y.push_back(coefficient);
    }
    for (const auto& coefficients : pwp.coeff_z) {
        msg::Polynomial3 coefficient;
        coefficient.a = coefficients(0);
        coefficient.b = coefficients(1);
        coefficient.c = coefficients(2);
        coefficient.d = coefficients(3);
        pwp_msg.coeff_z.push_back(coefficient);
    }
    return pwp_msg;
}

EKFState::EKFState(
        int                    state_size,
        const Eigen::MatrixXd& Q_init,
        const Eigen::MatrixXd& R_init,
        double                 time,
        const Eigen::Vector3d& bbox_init,
        int                    id_val)
{
    x            = Eigen::VectorXd::Zero(state_size);
    P            = Eigen::MatrixXd::Identity(state_size, state_size);
    Q            = Q_init;
    R            = R_init;
    time_updated = time;
    state_time   = time;
    bbox         = bbox_init;
    id           = id_val;

    color.r = static_cast<float>(rand()) / RAND_MAX;
    color.g = static_cast<float>(rand()) / RAND_MAX;
    color.b = static_cast<float>(rand()) / RAND_MAX;
    color.a = 0.4F;
}

ObstacleTracker::ObstacleTracker(const ObstacleTrackerParams& params, rclcpp::Logger logger) :
        params_(params),
        logger_(logger)
{
    if (!std::isfinite(params_.cluster_tolerance) || params_.cluster_tolerance <= 0.0)
        throw std::invalid_argument("cluster_tolerance must be finite and positive");
    if (!std::isfinite(params_.tracking_voxel_size) || params_.tracking_voxel_size < 0.0)
        throw std::invalid_argument("tracking_voxel_size must be finite and non-negative");
    if (params_.min_cluster_size < 1 || params_.max_cluster_size < params_.min_cluster_size)
        throw std::invalid_argument("cluster sizes must satisfy 1 <= min_cluster_size <= max_cluster_size");
    if (!std::isfinite(params_.cluster_bbox_cutoff_size) || params_.cluster_bbox_cutoff_size <= 0.0)
        throw std::invalid_argument("cluster_bbox_cutoff_size must be finite and positive");
    if (!std::isfinite(params_.centroid_measurement_noise) || params_.centroid_measurement_noise <= 0.0)
        throw std::invalid_argument("centroid_measurement_noise must be finite and positive");
    if (!std::isfinite(params_.mahalanobis_gate_squared) || params_.mahalanobis_gate_squared <= 0.0)
        throw std::invalid_argument("mahalanobis_gate_squared must be finite and positive");
    if (!std::isfinite(params_.maximum_association_distance) || params_.maximum_association_distance <= 0.0)
        throw std::invalid_argument("maximum_association_distance must be finite and positive");
    if (params_.confirmation_hits < 1)
        throw std::invalid_argument("confirmation_hits must be positive");
    if (params_.tentative_max_missed_scans < 0)
        throw std::invalid_argument("tentative_max_missed_scans must be non-negative");
    if (!std::isfinite(params_.time_to_delete_old_obstacles) || params_.time_to_delete_old_obstacles <= 0.0)
        throw std::invalid_argument("time_to_delete_old_obstacles must be finite and positive");
    if (!std::isfinite(params_.adaptive_kf_alpha) || params_.adaptive_kf_alpha < 0.0 || params_.adaptive_kf_alpha > 1.0)
        throw std::invalid_argument("adaptive_kf_alpha must be finite and in [0, 1]");
    if (params_.max_history_size < 1 || params_.min_observations_for_prediction < 1)
        throw std::invalid_argument("history and prediction observation counts must be positive");
    if (!std::isfinite(params_.prediction_horizon) || params_.prediction_horizon <= 0.0)
        throw std::invalid_argument("prediction_horizon must be finite and positive");
    if (!std::isfinite(params_.cutoff_length_threshold) || params_.cutoff_length_threshold < 0.0)
        throw std::invalid_argument("cutoff_length_threshold must be finite and non-negative");
    if (!std::isfinite(params_.max_obstacle_velocity) || params_.max_obstacle_velocity <= 0.0)
        throw std::invalid_argument("max_obstacle_velocity must be finite and positive");
    if (!std::isfinite(params_.max_obstacle_acceleration) || params_.max_obstacle_acceleration <= 0.0)
        throw std::invalid_argument("max_obstacle_acceleration must be finite and positive");
}

void ObstacleTracker::setFrameId(std::string frame_id)
{
    params_.frame_id = std::move(frame_id);
}

TrackingResult ObstacleTracker::update(const cilantro::PointCloud3f& dynamic_cloud, double current_time_sec)
{
    const auto     total_start = SteadyClock::now();
    TrackingResult result;
    result.input_point_count = static_cast<std::size_t>(dynamic_cloud.points.cols());

    const auto cleanup_start = SteadyClock::now();
    deleteOldStates(current_time_sec);
    const auto cleanup_end          = SteadyClock::now();
    result.timings.state_cleanup_ms = elapsedMilliseconds(cleanup_start, cleanup_end);

    const auto                   finite_filter_start = SteadyClock::now();
    const cilantro::VectorSet3f* points              = &dynamic_cloud.points;
    cilantro::VectorSet3f        finite_points;
    if (!dynamic_cloud.isEmpty() && !dynamic_cloud.points.allFinite()) {
        finite_points.resize(3, dynamic_cloud.points.cols());
        Eigen::Index point_count = 0;
        for (Eigen::Index index = 0; index < dynamic_cloud.points.cols(); ++index) {
            if (dynamic_cloud.points.col(index).allFinite())
                finite_points.col(point_count++) = dynamic_cloud.points.col(index);
        }
        finite_points.conservativeResize(Eigen::NoChange, point_count);
        points = &finite_points;
    }
    const auto finite_filter_end    = SteadyClock::now();
    result.timings.finite_filter_ms = elapsedMilliseconds(finite_filter_start, finite_filter_end);
    result.finite_point_count       = static_cast<std::size_t>(points->cols());

    const auto                   downsampling_start = SteadyClock::now();
    const cilantro::VectorSet3f* clustering_points  = points;
    cilantro::VectorSet3f        downsampled_points;
    if (params_.tracking_voxel_size > 0.0 && points->cols() > 0) {
        cilantro::PointsGridDownsampler3f(*points, static_cast<float>(params_.tracking_voxel_size), false)
                .getDownsampledPoints(downsampled_points);
        clustering_points = &downsampled_points;
    }
    const auto downsampling_end    = SteadyClock::now();
    result.timings.downsampling_ms = elapsedMilliseconds(downsampling_start, downsampling_end);
    result.downsampled_point_count = static_cast<std::size_t>(clustering_points->cols());

    std::vector<ClusterDetection> detections;
    if (clustering_points->cols() > 0) {
        const auto                                 clustering_start = SteadyClock::now();
        cilantro::ConnectedComponentExtraction3f<> cluster_extraction(*clustering_points);
        // max_cluster_size is applied in extractDetections() because cilantro drops larger clusters silently.
        cluster_extraction.segment(
                cilantro::RadiusNeighborhoodSpecification<float>(
                        static_cast<float>(params_.cluster_tolerance * params_.cluster_tolerance)),
                cilantro::AlwaysTrueEvaluator<float>(),
                static_cast<std::size_t>(params_.min_cluster_size));
        const auto& cluster_indices    = cluster_extraction.getClusterToPointIndicesMap();
        const auto  clustering_end     = SteadyClock::now();
        result.timings.clustering_ms   = elapsedMilliseconds(clustering_start, clustering_end);
        result.candidate_cluster_count = cluster_indices.size();

        const auto feature_start  = SteadyClock::now();
        detections                = extractDetections(*clustering_points, cluster_indices, result);
        const auto feature_end    = SteadyClock::now();
        result.timings.feature_ms = elapsedMilliseconds(feature_start, feature_end);
    }
    result.accepted_cluster_count = detections.size();

    const auto kf_prediction_start = SteadyClock::now();
    predictStates(current_time_sec);
    const auto kf_prediction_end    = SteadyClock::now();
    result.timings.kf_prediction_ms = elapsedMilliseconds(kf_prediction_start, kf_prediction_end);

    const auto      association_start = SteadyClock::now();
    Eigen::MatrixXd costs
            = Eigen::MatrixXd::Constant(ekf_states_.size(), detections.size(), params_.mahalanobis_gate_squared);
    for (Eigen::Index track_index = 0; track_index < costs.rows(); ++track_index) {
        const EKFState& state = ekf_states_[static_cast<std::size_t>(track_index)];

        // A track seen only once has no velocity yet, so allow for the distance it may have covered since then.
        double maximum_distance = params_.maximum_association_distance;
        if (state.hit_count == 1)
            maximum_distance += params_.max_obstacle_velocity * (current_time_sec - state.time_updated);

        for (Eigen::Index detection_index = 0; detection_index < costs.cols(); ++detection_index) {
            const ClusterDetection& detection = detections[static_cast<std::size_t>(detection_index)];
            if ((detection.centroid - state.x.head<3>()).norm() > maximum_distance)
                continue;

            const double distance = mahalanobisDistanceSquared(state, detection);
            if (std::isfinite(distance) && distance < params_.mahalanobis_gate_squared)
                costs(track_index, detection_index) = distance;
        }
    }
    const std::vector<int> assignment      = solveHungarianAssignment(costs, params_.mahalanobis_gate_squared);
    const auto             association_end = SteadyClock::now();
    result.timings.association_ms          = elapsedMilliseconds(association_start, association_end);

    const auto        state_update_start = SteadyClock::now();
    std::vector<bool> matched_detections(detections.size(), false);
    const std::size_t existing_track_count = ekf_states_.size();
    for (std::size_t track_index = 0; track_index < existing_track_count; ++track_index) {
        EKFState& state           = ekf_states_[track_index];
        const int detection_index = assignment[track_index];
        if (detection_index < 0) {
            ++state.miss_count;
            continue;
        }

        const ClusterDetection& detection = detections[static_cast<std::size_t>(detection_index)];
        if (!aekfUpdate(
                    state,
                    detection.centroid,
                    detection.centroid_covariance,
                    params_.adaptive_kf_alpha,
                    current_time_sec,
                    detection.bbox,
                    detection.bbox_center_offset,
                    params_.use_adaptive_kf)) {
            ++state.miss_count;
            continue;
        }
        constrainMotion(state);
        appendToHistory(state, current_time_sec, detection.centroid);
        ++state.hit_count;
        state.miss_count = 0;
        state.confirmed  = state.confirmed || state.hit_count >= params_.confirmation_hits;
        matched_detections[static_cast<std::size_t>(detection_index)] = true;
        ++result.matched_track_count;
    }

    for (std::size_t detection_index = 0; detection_index < detections.size(); ++detection_index) {
        if (matched_detections[detection_index])
            continue;

        const ClusterDetection& detection = detections[detection_index];
        Eigen::MatrixXd         Q_avg;
        Eigen::MatrixXd         R_avg;
        calculateAverageQandR(Q_avg, R_avg);
        EKFState new_state(kStateSize, Q_avg, R_avg, current_time_sec, detection.bbox, next_ekf_id_++);
        new_state.x.head<3>()             = detection.centroid;
        new_state.P.topLeftCorner<3, 3>() = detection.centroid_covariance + R_avg;
        new_state.P.bottomRightCorner<3, 3>()
                = Eigen::Matrix3d::Identity() * std::pow(0.5 * params_.max_obstacle_velocity, 2);
        new_state.bbox_center_offset        = detection.bbox_center_offset;
        new_state.last_observed_bbox_center = detection.centroid + detection.bbox_center_offset;
        new_state.confirmed                 = params_.confirmation_hits <= 1;
        appendToHistory(new_state, current_time_sec, detection.centroid);
        ekf_states_.push_back(std::move(new_state));
        ++result.new_track_count;
    }

    deleteOldStates(current_time_sec);
    const auto state_update_end    = SteadyClock::now();
    result.timings.state_update_ms = elapsedMilliseconds(state_update_start, state_update_end);

    result.active_track_count = ekf_states_.size();
    for (const auto& state : ekf_states_) {
        if (!state.confirmed)
            continue;
        ++result.confirmed_track_count;
        if (state.miss_count > 0)
            ++result.coasting_track_count;
    }

    const auto bbox_markers_start = SteadyClock::now();
    generateBoxMarkers(result);
    const auto bbox_markers_end    = SteadyClock::now();
    result.timings.bbox_markers_ms = elapsedMilliseconds(bbox_markers_start, bbox_markers_end);

    const auto prediction_start = SteadyClock::now();
    generatePredictions(current_time_sec, result);
    const auto prediction_end    = SteadyClock::now();
    result.timings.prediction_ms = elapsedMilliseconds(prediction_start, prediction_end);
    result.timings.total_ms      = elapsedMilliseconds(total_start, prediction_end);
    return result;
}

void ObstacleTracker::appendToHistory(EKFState& state, double time, const Eigen::Vector3d& pos)
{
    state.position_history.emplace_back(time, pos);
    if (static_cast<int>(state.position_history.size()) > params_.max_history_size) {
        state.position_history.erase(state.position_history.begin());
    }
}

void ObstacleTracker::ekfPredict(EKFState& state, double dt) const
{
    Eigen::MatrixXd F = Eigen::MatrixXd::Identity(kStateSize, kStateSize);
    F.topRightCorner<3, 3>().diagonal().setConstant(dt);

    state.x = F * state.x;
    state.P = F * state.P.selfadjointView<Eigen::Lower>() * F.transpose() + state.Q * (dt / kNoisePeriod);

    // The adaptive Q vanishes while an obstacle moves steadily. This random-acceleration term keeps the filter able to
    // follow it when it stops or turns.
    const double velocity_variance = std::pow(params_.max_obstacle_acceleration, 2) * kNoisePeriod * dt;
    state.P.topLeftCorner<3, 3>().diagonal().array() += 0.25 * dt * dt * velocity_variance;
    state.P.topRightCorner<3, 3>().diagonal().array() += 0.5 * dt * velocity_variance;
    state.P.bottomLeftCorner<3, 3>().diagonal().array() += 0.5 * dt * velocity_variance;
    state.P.bottomRightCorner<3, 3>().diagonal().array() += velocity_variance;
}

bool ObstacleTracker::aekfUpdate(
        EKFState&              state,
        const Eigen::Vector3d& z,
        const Eigen::Matrix3d& measurement_covariance,
        double                 alpha,
        double                 time_updated,
        const Eigen::Vector3d& bbox,
        const Eigen::Vector3d& bbox_center_offset,
        bool                   use_adaptive)
{
    Eigen::Matrix<double, 3, kStateSize> H = Eigen::Matrix<double, 3, kStateSize>::Zero();
    H.leftCols<3>().setIdentity();

    const Eigen::Vector3d innovation                       = z - H * state.x;
    Eigen::Matrix3d       effective_measurement_covariance = state.R + measurement_covariance;
    effective_measurement_covariance
            = 0.5 * (effective_measurement_covariance + effective_measurement_covariance.transpose());
    Eigen::Matrix3d innovation_covariance
            = H * state.P.selfadjointView<Eigen::Lower>() * H.transpose() + effective_measurement_covariance;
    innovation_covariance.diagonal().array() += 1e-9;
    const Eigen::LDLT<Eigen::Matrix3d> decomposition(innovation_covariance);
    if (decomposition.info() != Eigen::Success || decomposition.vectorD().minCoeff() <= 0.0)
        return false;

    const Eigen::MatrixXd gain = state.P.selfadjointView<Eigen::Lower>() * H.transpose()
                               * decomposition.solve(Eigen::Matrix3d::Identity());

    state.x                        = state.x + gain * innovation;
    const Eigen::Vector3d residual = z - H * state.x;

    if (use_adaptive) {
        state.R = alpha * state.R + (1.0 - alpha) * (residual * residual.transpose() + H * state.P * H.transpose());
        // The correction accumulated since the last update, which can be several scans ago.
        const double          noise_periods = std::max(time_updated - state.time_updated, 0.01) / kNoisePeriod;
        const Eigen::VectorXd correction    = gain * innovation;
        state.Q = alpha * state.Q + (1.0 - alpha) * (correction * correction.transpose()) / noise_periods;
    } else {
        state.R = Eigen::MatrixXd::Identity(3, 3) * 0.1;
        state.Q = Eigen::MatrixXd::Identity(kStateSize, kStateSize) * 0.01;
    }

    const Eigen::MatrixXd identity_minus_gain_h = Eigen::MatrixXd::Identity(kStateSize, kStateSize) - gain * H;
    state.P = identity_minus_gain_h * state.P.selfadjointView<Eigen::Lower>() * identity_minus_gain_h.transpose()
            + gain * effective_measurement_covariance * gain.transpose();
    state.P                         = 0.5 * (state.P + state.P.transpose());
    state.time_updated              = time_updated;
    state.state_time                = time_updated;
    state.bbox                      = 0.5 * state.bbox + 0.5 * bbox;
    state.bbox_center_offset        = 0.5 * state.bbox_center_offset + 0.5 * bbox_center_offset;
    state.last_observed_bbox_center = z + bbox_center_offset;
    return true;
}

double ObstacleTracker::mahalanobisDistanceSquared(const EKFState& state, const ClusterDetection& detection)
{
    const Eigen::Vector3d innovation      = detection.centroid - state.x.head<3>();
    Eigen::Matrix3d innovation_covariance = state.P.topLeftCorner<3, 3>() + state.R + detection.centroid_covariance;
    innovation_covariance                 = 0.5 * (innovation_covariance + innovation_covariance.transpose());
    innovation_covariance.diagonal().array() += 1e-9;

    const Eigen::LDLT<Eigen::Matrix3d> decomposition(innovation_covariance);
    if (decomposition.info() != Eigen::Success || decomposition.vectorD().minCoeff() <= 0.0)
        return std::numeric_limits<double>::infinity();

    const double distance = innovation.dot(decomposition.solve(innovation));
    return distance >= 0.0 ? distance : std::numeric_limits<double>::infinity();
}

void ObstacleTracker::deleteOldStates(double current_time)
{
    for (auto it = ekf_states_.begin(); it != ekf_states_.end();) {
        const bool timed_out         = current_time - it->time_updated > params_.time_to_delete_old_obstacles;
        const bool tentative_expired = !it->confirmed && it->miss_count > params_.tentative_max_missed_scans;
        if (timed_out || tentative_expired)
            it = ekf_states_.erase(it);
        else
            ++it;
    }
}

void ObstacleTracker::predictStates(double current_time)
{
    for (auto& state : ekf_states_) {
        const double dt = current_time - state.state_time;
        if (dt <= 1e-6)
            continue;
        ekfPredict(state, dt);
        constrainMotion(state);
        state.state_time = current_time;
    }
}

void ObstacleTracker::constrainMotion(EKFState& state) const
{
    auto         velocity = state.x.segment<3>(3);
    const double speed    = velocity.norm();
    if (speed > params_.max_obstacle_velocity)
        velocity *= params_.max_obstacle_velocity / speed;
}

Eigen::Vector3d ObstacleTracker::outputPosition(const EKFState& state)
{
    if (state.miss_count == 0)
        return state.last_observed_bbox_center;
    return state.x.head<3>() + state.bbox_center_offset;
}

void ObstacleTracker::calculateAverageQandR(Eigen::MatrixXd& Q_avg, Eigen::MatrixXd& R_avg)
{
    Q_avg = Eigen::MatrixXd::Zero(kStateSize, kStateSize);
    R_avg = Eigen::MatrixXd::Zero(3, 3);

    if (!ekf_states_.empty()) {
        for (const auto& state : ekf_states_) {
            Q_avg += state.Q;
            R_avg += state.R;
        }
        Q_avg /= static_cast<double>(ekf_states_.size());
        R_avg /= static_cast<double>(ekf_states_.size());
    } else {
        Q_avg = Eigen::MatrixXd::Identity(kStateSize, kStateSize) * 0.01;
        R_avg = Eigen::MatrixXd::Identity(3, 3) * 0.1;
    }
}

std::vector<ClusterDetection> ObstacleTracker::extractDetections(
        const Eigen::Matrix<float, 3, Eigen::Dynamic>& cloud,
        const std::vector<std::vector<std::size_t>>&   indices,
        TrackingResult&                                result) const
{
    std::vector<ClusterDetection> detections;
    detections.reserve(indices.size());
    const double noise_variance = params_.centroid_measurement_noise * params_.centroid_measurement_noise;

    for (const auto& cluster : indices) {
        if (cluster.empty())
            continue;
        if (cluster.size() > static_cast<std::size_t>(params_.max_cluster_size)) {
            ++result.oversized_cluster_count;
            continue;
        }

        Eigen::Vector3d min_point = Eigen::Vector3d::Constant(std::numeric_limits<double>::max());
        Eigen::Vector3d max_point = Eigen::Vector3d::Constant(std::numeric_limits<double>::lowest());
        Eigen::Vector3d centroid  = Eigen::Vector3d::Zero();

        for (const std::size_t index : cluster) {
            const Eigen::Vector3d position = cloud.col(static_cast<Eigen::Index>(index)).cast<double>();
            min_point                      = min_point.cwiseMin(position);
            max_point                      = max_point.cwiseMax(position);
            centroid += position;
        }
        centroid /= static_cast<double>(cluster.size());

        const Eigen::Vector3d raw_bbox = max_point - min_point;
        if (raw_bbox.maxCoeff() > params_.cluster_bbox_cutoff_size) {
            ++result.oversized_bbox_count;
            continue;
        }

        Eigen::Matrix3d sample_covariance = Eigen::Matrix3d::Zero();
        if (cluster.size() > 1) {
            for (const std::size_t index : cluster) {
                const Eigen::Vector3d delta = cloud.col(static_cast<Eigen::Index>(index)).cast<double>() - centroid;
                sample_covariance.noalias() += delta * delta.transpose();
            }
            sample_covariance /= static_cast<double>(cluster.size() - 1);
        }

        ClusterDetection detection;
        detection.centroid            = centroid;
        detection.bbox                = raw_bbox;
        detection.bbox_center_offset  = 0.5 * (min_point + max_point) - centroid;
        detection.centroid_covariance = sample_covariance / static_cast<double>(cluster.size());
        detection.centroid_covariance.diagonal().array() += noise_variance;
        detection.point_count = cluster.size();
        detections.push_back(detection);
    }
    return detections;
}

void ObstacleTracker::generatePredictions(double current_time_sec, TrackingResult& result)
{
    std::unordered_set<int> current_marker_ids;

    for (const auto& ekf : ekf_states_) {
        if (!ekf.confirmed)
            continue;

        const auto&           history          = ekf.position_history;
        const Eigen::Vector3d current_position = outputPosition(ekf);

        if (static_cast<int>(history.size()) < params_.min_observations_for_prediction)
            continue;

        Eigen::Vector3d velocity(ekf.x[3], ekf.x[4], ekf.x[5]);
        const double    speed = velocity.norm();
        if (speed < params_.cutoff_length_threshold)
            continue;

        if (speed > params_.max_obstacle_velocity)
            velocity *= params_.max_obstacle_velocity / speed;

        PiecewisePolynomial pwp;
        pwp.times = {current_time_sec, current_time_sec + params_.prediction_horizon};
        pwp.coeff_x.push_back({0.0, 0.0, velocity.x(), current_position.x()});
        pwp.coeff_y.push_back({0.0, 0.0, velocity.y(), current_position.y()});
        pwp.coeff_z.push_back({0.0, 0.0, velocity.z(), current_position.z()});

        msg::DynamicObstacleTrajectory trajectory;
        trajectory.header.frame_id = params_.frame_id;
        trajectory.id              = ekf.id;
        trajectory.pos.x           = current_position.x();
        trajectory.pos.y           = current_position.y();
        trajectory.pos.z           = current_position.z();
        trajectory.mode            = "pwp";
        trajectory.bbox            = {
                static_cast<float>(ekf.bbox.x()), static_cast<float>(ekf.bbox.y()), static_cast<float>(ekf.bbox.z())};
        trajectory.pwp = convertPiecewisePolynomialMessage(pwp);
        trajectory.ekf_cov_p
                = {static_cast<float>(ekf.P(0, 0)), static_cast<float>(ekf.P(1, 1)), static_cast<float>(ekf.P(2, 2))};
        trajectory.ekf_cov_q
                = {static_cast<float>(ekf.Q(0, 0)), static_cast<float>(ekf.Q(1, 1)), static_cast<float>(ekf.Q(2, 2))};
        trajectory.ekf_cov_r
                = {static_cast<float>(ekf.R(0, 0)), static_cast<float>(ekf.R(1, 1)), static_cast<float>(ekf.R(2, 2))};
        trajectory.poly_cov        = {0.0F, 0.0F, 0.0F};
        trajectory.poly_coeffs_x   = {static_cast<float>(velocity.x()), static_cast<float>(current_position.x())};
        trajectory.poly_coeffs_y   = {static_cast<float>(velocity.y()), static_cast<float>(current_position.y())};
        trajectory.poly_coeffs_z   = {static_cast<float>(velocity.z()), static_cast<float>(current_position.z())};
        trajectory.poly_start_time = current_time_sec;
        trajectory.poly_end_time   = current_time_sec + params_.prediction_horizon;
        trajectory.is_agent        = false;
        result.trajectories.push_back(trajectory);

        current_marker_ids.insert(ekf.id);

        visualization_msgs::msg::Marker arrow;
        arrow.header.frame_id    = params_.frame_id;
        arrow.ns                 = "predicted_obstacle_trajectory";
        arrow.id                 = ekf.id;
        arrow.type               = visualization_msgs::msg::Marker::ARROW;
        arrow.action             = visualization_msgs::msg::Marker::ADD;
        arrow.lifetime           = rclcpp::Duration::from_seconds(0.0);
        arrow.pose.orientation.w = 1.0;
        arrow.scale.x            = 0.10;
        arrow.scale.y            = 0.20;
        arrow.scale.z            = 0.25;
        arrow.color              = ekf.color;
        arrow.color.a            = 1.0F;
        arrow.points.resize(2);
        arrow.points[0].x = current_position.x();
        arrow.points[0].y = current_position.y();
        arrow.points[0].z = current_position.z();
        arrow.points[1].x = current_position.x() + velocity.x() * params_.prediction_horizon;
        arrow.points[1].y = current_position.y() + velocity.y() * params_.prediction_horizon;
        arrow.points[1].z = current_position.z() + velocity.z() * params_.prediction_horizon;
        result.prediction_markers.markers.push_back(arrow);
    }

    for (const int id : previous_prediction_marker_ids_) {
        if (current_marker_ids.count(id) != 0)
            continue;

        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = params_.frame_id;
        marker.ns              = "predicted_obstacle_trajectory";
        marker.id              = id;
        marker.action          = visualization_msgs::msg::Marker::DELETE;
        result.prediction_markers.markers.push_back(marker);
    }
    previous_prediction_marker_ids_ = std::move(current_marker_ids);
}

void ObstacleTracker::generateBoxMarkers(TrackingResult& result)
{
    std::unordered_set<int> current_marker_ids;

    for (const auto& state : ekf_states_) {
        if (!state.confirmed)
            continue;

        current_marker_ids.insert(state.id);

        const Eigen::Vector3d center = outputPosition(state);
        const double          cx     = center.x();
        const double          cy     = center.y();
        const double          cz     = center.z();
        const double          hx     = std::max(state.bbox.x(), 0.05) * 0.5;
        const double          hy     = std::max(state.bbox.y(), 0.05) * 0.5;
        const double          hz     = std::max(state.bbox.z(), 0.05) * 0.5;

        visualization_msgs::msg::Marker wire;
        wire.header.frame_id    = params_.frame_id;
        wire.ns                 = "obstacle_bbox";
        wire.id                 = state.id;
        wire.type               = visualization_msgs::msg::Marker::LINE_LIST;
        wire.action             = visualization_msgs::msg::Marker::ADD;
        wire.lifetime           = rclcpp::Duration::from_seconds(0.0);
        wire.scale.x            = 0.06;
        wire.color              = state.color;
        wire.color.a            = 1.0F;
        wire.pose.orientation.w = 1.0;
        wire.points.reserve(24);

        auto add_edge = [&](double x1, double y1, double z1, double x2, double y2, double z2) {
            geometry_msgs::msg::Point p1;
            geometry_msgs::msg::Point p2;
            p1.x = x1;
            p1.y = y1;
            p1.z = z1;
            p2.x = x2;
            p2.y = y2;
            p2.z = z2;
            wire.points.push_back(p1);
            wire.points.push_back(p2);
        };

        add_edge(cx - hx, cy - hy, cz - hz, cx + hx, cy - hy, cz - hz);
        add_edge(cx + hx, cy - hy, cz - hz, cx + hx, cy + hy, cz - hz);
        add_edge(cx + hx, cy + hy, cz - hz, cx - hx, cy + hy, cz - hz);
        add_edge(cx - hx, cy + hy, cz - hz, cx - hx, cy - hy, cz - hz);
        add_edge(cx - hx, cy - hy, cz + hz, cx + hx, cy - hy, cz + hz);
        add_edge(cx + hx, cy - hy, cz + hz, cx + hx, cy + hy, cz + hz);
        add_edge(cx + hx, cy + hy, cz + hz, cx - hx, cy + hy, cz + hz);
        add_edge(cx - hx, cy + hy, cz + hz, cx - hx, cy - hy, cz + hz);
        add_edge(cx - hx, cy - hy, cz - hz, cx - hx, cy - hy, cz + hz);
        add_edge(cx + hx, cy - hy, cz - hz, cx + hx, cy - hy, cz + hz);
        add_edge(cx + hx, cy + hy, cz - hz, cx + hx, cy + hy, cz + hz);
        add_edge(cx - hx, cy + hy, cz - hz, cx - hx, cy + hy, cz + hz);
        result.bbox_markers.markers.push_back(wire);

        visualization_msgs::msg::Marker sphere;
        sphere.header.frame_id    = params_.frame_id;
        sphere.ns                 = "obstacle_centroid";
        sphere.id                 = state.id;
        sphere.type               = visualization_msgs::msg::Marker::SPHERE;
        sphere.action             = visualization_msgs::msg::Marker::ADD;
        sphere.lifetime           = rclcpp::Duration::from_seconds(0.0);
        sphere.pose.position.x    = cx;
        sphere.pose.position.y    = cy;
        sphere.pose.position.z    = cz;
        sphere.pose.orientation.w = 1.0;
        sphere.scale.x            = 0.2;
        sphere.scale.y            = 0.2;
        sphere.scale.z            = 0.2;
        sphere.color              = state.color;
        sphere.color.a            = 1.0F;
        result.bbox_markers.markers.push_back(sphere);
    }

    for (const int id : previous_bbox_marker_ids_) {
        if (current_marker_ids.count(id) != 0)
            continue;

        visualization_msgs::msg::Marker bbox_delete;
        bbox_delete.header.frame_id = params_.frame_id;
        bbox_delete.ns              = "obstacle_bbox";
        bbox_delete.id              = id;
        bbox_delete.action          = visualization_msgs::msg::Marker::DELETE;
        result.bbox_markers.markers.push_back(bbox_delete);

        visualization_msgs::msg::Marker centroid_delete;
        centroid_delete.header.frame_id = params_.frame_id;
        centroid_delete.ns              = "obstacle_centroid";
        centroid_delete.id              = id;
        centroid_delete.action          = visualization_msgs::msg::Marker::DELETE;
        result.bbox_markers.markers.push_back(centroid_delete);
    }
    previous_bbox_marker_ids_ = std::move(current_marker_ids);
}

std::vector<TrackedObstacle> ObstacleTracker::getTrackedObstacles() const
{
    std::vector<TrackedObstacle> result;
    result.reserve(ekf_states_.size());
    const double velocity_threshold_squared = params_.velocity_threshold * params_.velocity_threshold;

    for (const auto& ekf : ekf_states_) {
        if (!ekf.confirmed)
            continue;

        if (ekf.position_history.size() < static_cast<size_t>(params_.min_observations_for_prediction))
            continue;

        if (ekf.x.segment<3>(3).squaredNorm() < velocity_threshold_squared)
            continue;

        result.push_back({outputPosition(ekf), ekf.bbox, ekf.id});
    }
    return result;
}

} // namespace dynamic_obstacle_tracker
