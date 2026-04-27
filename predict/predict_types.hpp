#pragma once

#include <Eigen/Dense>
#include <chrono>

namespace HNU_NHS_Vision::auto_aim {

struct TargetMeasurement {
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    double yaw = 0.0;
    std::chrono::steady_clock::time_point timestamp;
    bool detected = false;
    int id = -1;
};

struct TargetState {
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
    Eigen::Vector3d predicted_position = Eigen::Vector3d::Zero();
    double yaw = 0.0;
    bool valid = false;
    int id = -1;
};

}