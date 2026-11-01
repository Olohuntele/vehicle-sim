#include "pure_pursuit.hpp"
#include <iostream>
#include <cmath>
#include <algorithm>

namespace vehicle_sim {

PurePursuitController::PurePursuitController(const PurePursuitConfig& config)
    : config_(config), current_target_index_(0) {}

void PurePursuitController::setConfig(const PurePursuitConfig& config) {
    config_ = config;
}

const PurePursuitConfig& PurePursuitController::getConfig() const {
    return config_;
}

void PurePursuitController::reset() {
    current_target_index_ = 0;
    last_nearest_seg_ = 0;
}

bool PurePursuitController::validateInputs(const Pose2D& pose, const std::vector<Waypoint>& waypoints) const {
    // Check pose finiteness
    if (!std::isfinite(pose.x) || !std::isfinite(pose.z) ||
        !std::isfinite(pose.heading) || !std::isfinite(pose.velocity)) {
        return false;
    }

    // Check configuration parameters
    if (!std::isfinite(config_.wheelbase) || config_.wheelbase <= 0.0 ||
        !std::isfinite(config_.lookahead_distance) || config_.lookahead_distance <= 0.0 ||
        !std::isfinite(config_.max_steering_angle) || config_.max_steering_angle <= 0.0 ||
        !std::isfinite(config_.arrival_tolerance) || config_.arrival_tolerance < 0.0) {
        return false;
    }

    // Check waypoints finiteness
    for (const auto& wp : waypoints) {
        if (!std::isfinite(wp.x) || !std::isfinite(wp.z)) {
            return false;
        }
    }

    return true;
}

double PurePursuitController::computeCrossTrackError(const Pose2D& pose, const std::vector<Waypoint>& waypoints, size_t& nearest_seg_idx) const {
    if (waypoints.empty()) return 0.0;
    if (waypoints.size() == 1) {
        return std::hypot(waypoints[0].x - pose.x, waypoints[0].z - pose.z);
    }

    double min_dist_sq = 1e18;
    size_t start_seg = last_nearest_seg_;
    nearest_seg_idx = start_seg;

    for (size_t i = start_seg; i < waypoints.size() - 1; ++i) {
        double x1 = waypoints[i].x;
        double z1 = waypoints[i].z;
        double x2 = waypoints[i + 1].x;
        double z2 = waypoints[i + 1].z;

        double dx = x2 - x1;
        double dz = z2 - z1;
        double len_sq = dx * dx + dz * dz;

        // Handle degenerate/duplicate waypoints (zero segment length)
        if (len_sq < 1e-6) {
            continue;
        }

        double t_unclamped = ((pose.x - x1) * dx + (pose.z - z1) * dz) / len_sq;
        double t = std::clamp(t_unclamped, 0.0, 1.0);

        double proj_x = x1 + t * dx;
        double proj_z = z1 + t * dz;

        double dist_sq = (pose.x - proj_x) * (pose.x - proj_x) + (pose.z - proj_z) * (pose.z - proj_z);
        if (t_unclamped >= -0.1 && dist_sq < min_dist_sq) {
            min_dist_sq = dist_sq;
            nearest_seg_idx = i;
        }
    }

    if (min_dist_sq > 1e16) {
        // Fallback if all segments were degenerate
        min_dist_sq = (waypoints[0].x - pose.x) * (waypoints[0].x - pose.x) + 
                      (waypoints[0].z - pose.z) * (waypoints[0].z - pose.z);
        nearest_seg_idx = 0;
    }

    const_cast<PurePursuitController*>(this)->last_nearest_seg_ = nearest_seg_idx;

    return std::sqrt(min_dist_sq);
}

SteeringOutput PurePursuitController::computeSteering(const Pose2D& ego_pose, const std::vector<Waypoint>& waypoints) {
    SteeringOutput output;

    // 1. Validate inputs
    if (!validateInputs(ego_pose, waypoints)) {
        output.valid = false;
        output.fault_detected = true;
        output.fault_reason = "Invalid or non-finite inputs detected in Pose2D, config, or waypoints";
        output.steering_command = 0.0;
        output.steering_angle = 0.0;
        return output;
    }

    // 2. Handle empty route
    if (waypoints.empty()) {
        output.valid = true;
        output.route_completed = true;
        output.steering_command = 0.0;
        output.steering_angle = 0.0;
        return output;
    }

    // 3. Final arrival check (check distance to final waypoint or passed final waypoint)
    double dist_to_final = std::hypot(waypoints.back().x - ego_pose.x,
                                      waypoints.back().z - ego_pose.z);
    bool passed_final = false;
    if (waypoints.size() >= 2) {
        size_t n = waypoints.size();
        double seg_dx = waypoints[n-1].x - waypoints[n-2].x;
        double seg_dz = waypoints[n-1].z - waypoints[n-2].z;
        double ego_dx = ego_pose.x - waypoints[n-1].x;
        double ego_dz = ego_pose.z - waypoints[n-1].z;
        double dot = ego_dx * seg_dx + ego_dz * seg_dz;
        if (dot > 0.0) {
            passed_final = true;
        }
    }

    if (dist_to_final <= config_.arrival_tolerance || passed_final) {
        output.valid = true;
        output.route_completed = true;
        output.steering_command = 0.0;
        output.steering_angle = 0.0;
        output.target_waypoint_index = waypoints.size() - 1;
        current_target_index_ = waypoints.size() - 1;
        last_nearest_seg_ = waypoints.size() >= 2 ? waypoints.size() - 2 : 0;
        return output;
    }

    // Monotonic waypoint index progression advancement
    if (current_target_index_ < waypoints.size() - 1) {
        double dist_to_wp = std::hypot(waypoints[current_target_index_].x - ego_pose.x,
                                       waypoints[current_target_index_].z - ego_pose.z);
        double wx = waypoints[current_target_index_].x;
        double wz = waypoints[current_target_index_].z;
        size_t prev_idx = (current_target_index_ > 0) ? current_target_index_ - 1 : 0;
        double prev_x = waypoints[prev_idx].x;
        double prev_z = waypoints[prev_idx].z;

        double s_dx = wx - prev_x;
        double s_dz = wz - prev_z;
        double e_dx = ego_pose.x - wx;
        double e_dz = ego_pose.z - wz;
        double dot = e_dx * s_dx + e_dz * s_dz;

        if (dist_to_wp <= config_.arrival_tolerance || dot > 0.0) {
            current_target_index_ = std::min(current_target_index_ + 1, waypoints.size() - 1);
        }
    }
    last_nearest_seg_ = (current_target_index_ > 0) ? current_target_index_ - 1 : 0;
    last_nearest_seg_ = std::min(last_nearest_seg_, waypoints.size() >= 2 ? waypoints.size() - 2 : 0);

    // 5. Arc-length parameterized lookahead target selection along polyline
    double L_d = std::max(config_.lookahead_distance, config_.min_lookahead_distance);

    // 4. Compute cross-track error
    size_t nearest_seg = 0;
    output.cross_track_error = computeCrossTrackError(ego_pose, waypoints, nearest_seg);
    
    double target_x = waypoints.back().x;
    double target_z = waypoints.back().z;
    size_t target_wp_idx = waypoints.size() - 1;

    double x1 = waypoints[nearest_seg].x;
    double z1 = waypoints[nearest_seg].z;
    double x2 = waypoints[nearest_seg+1].x;
    double z2 = waypoints[nearest_seg+1].z;
    double dx_seg = x2 - x1;
    double dz_seg = z2 - z1;
    double len_sq = dx_seg * dx_seg + dz_seg * dz_seg;
    double t_proj = 0.0;
    if (len_sq > 1e-6) {
        t_proj = ((ego_pose.x - x1) * dx_seg + (ego_pose.z - z1) * dz_seg) / len_sq;
        t_proj = std::clamp(t_proj, 0.0, 1.0);
    }

    double remaining_dist = L_d;
    double current_x = x1 + t_proj * dx_seg;
    double current_z = z1 + t_proj * dz_seg;
    size_t seg_idx = nearest_seg;

    double seg_rem = std::hypot(x2 - current_x, z2 - current_z);
    if (seg_rem >= remaining_dist) {
        double ratio = (seg_rem > 1e-6) ? (remaining_dist / seg_rem) : 0.0;
        target_x = current_x + ratio * (x2 - current_x);
        target_z = current_z + ratio * (z2 - current_z);
        target_wp_idx = seg_idx + 1;
    } else {
        remaining_dist -= seg_rem;
        seg_idx++;
        bool matched = false;
        while (seg_idx < waypoints.size() - 1) {
            double sx1 = waypoints[seg_idx].x;
            double sz1 = waypoints[seg_idx].z;
            double sx2 = waypoints[seg_idx+1].x;
            double sz2 = waypoints[seg_idx+1].z;
            double s_len = std::hypot(sx2 - sx1, sz2 - sz1);

            if (s_len >= remaining_dist) {
                double ratio = (s_len > 1e-6) ? (remaining_dist / s_len) : 0.0;
                target_x = sx1 + ratio * (sx2 - sx1);
                target_z = sz1 + ratio * (sz2 - sz1);
                target_wp_idx = seg_idx + 1;
                matched = true;
                break;
            } else {
                remaining_dist -= s_len;
                seg_idx++;
            }
        }
        if (!matched) {
            target_x = waypoints.back().x;
            target_z = waypoints.back().z;
            target_wp_idx = waypoints.size() - 1;
        }
    }

    current_target_index_ = target_wp_idx;
    output.target_waypoint_index = current_target_index_;

    // 6. Transform target point into vehicle local coordinate frame
    // Coordinate Conventions:
    // - Z_veh: forward (along heading theta)
    // - X_veh: lateral (positive = LEFT, negative = RIGHT)
    double dx = target_x - ego_pose.x;
    double dz = target_z - ego_pose.z;
    double theta = ego_pose.heading;

    double z_veh = -dx * std::sin(theta) + dz * std::cos(theta); // Forward (+Z)
    double x_veh = -dx * std::cos(theta) - dz * std::sin(theta); // Left (+X is left)

    // 7. Pure Pursuit Curvature and Steering Angle Calculation
    // Curvature kappa = 2 * x_veh / L_d^2
    // Steering angle delta = atan(kappa * wheelbase)
    double ld_sq = std::max(L_d * L_d, 1e-4);
    double curvature = (2.0 * x_veh) / ld_sq;

    double steering_angle = std::atan(curvature * config_.wheelbase);
    steering_angle = std::clamp(steering_angle, -config_.max_steering_angle, config_.max_steering_angle);

    // 8. Output normalization [-1.0, 1.0] (+1.0 = full left, -1.0 = full right)
    double normalized_cmd = 0.0;
    if (config_.max_steering_angle > 1e-6) {
        normalized_cmd = steering_angle / config_.max_steering_angle;
    }
    normalized_cmd = std::clamp(normalized_cmd, -1.0, 1.0);

    if (!std::isfinite(steering_angle) || !std::isfinite(normalized_cmd)) {
        output.valid = false;
        output.fault_detected = true;
        output.fault_reason = "Non-finite steering angle or command computed";
        output.steering_command = 0.0;
        output.steering_angle = 0.0;
        return output;
    }

    output.valid = true;
    output.fault_detected = false;
    output.steering_angle = steering_angle;
    output.steering_command = normalized_cmd;
    output.dbg_nearest_seg = nearest_seg;
    output.dbg_target_x = target_x;
    output.dbg_target_z = target_z;
    output.dbg_x_veh = x_veh;
    output.dbg_z_veh = z_veh;

    return output;
}

} // namespace vehicle_sim
