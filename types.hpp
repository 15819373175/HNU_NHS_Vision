#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <vector>

#include <Eigen/Dense>
#include <opencv2/core.hpp>

enum class ArmorType : uint8_t {
    small,
    big
};

enum class ArmorName : uint8_t {
    one,
    two,
    three,
    four,
    five,
    outpost
};

enum class TrackerState : uint8_t {
    DETECTING,
    TRACKING,
    LOST
};

struct ArmorPose {
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    Eigen::Vector3d rotation = Eigen::Vector3d::Zero();
    ArmorType type = ArmorType::small;
    ArmorName name = ArmorName::one;
    float yaw = 0.0f;
    float reprojection_error = 0.0f;
};

struct SolveResult {
    std::vector<ArmorPose> armors;
    int frame_id = -1;
    std::chrono::steady_clock::time_point timestamp;
};

struct Target {
    ArmorPose armor;
    TrackerState state = TrackerState::DETECTING;
    int track_id = -1;
    int lost_count = 0;
    std::chrono::steady_clock::time_point last_seen;
};

struct TargetState {
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
    float yaw = 0.0f;
    float v_yaw = 0.0f;
    Eigen::MatrixXd covariance;
    std::chrono::steady_clock::time_point timestamp;
};

struct PlanCommand {
    bool control = false;
    bool fire = false;
    float yaw = 0.0f;
    float pitch = 0.0f;
    float yaw_vel = 0.0f;
    float pitch_vel = 0.0f;
    float yaw_acc = 0.0f;
    float pitch_acc = 0.0f;
    std::chrono::steady_clock::time_point timestamp;
};

struct GimbalState {
    float yaw = 0.0f;
    float pitch = 0.0f;
    std::chrono::steady_clock::time_point timestamp;
};