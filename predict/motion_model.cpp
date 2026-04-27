#include "motion_model.hpp"

MotionModel::MotionModel()
    : dt_(0.01),
      position_noise_(0.01),
      velocity_noise_(0.5),
      measurement_noise_(0.05) {
    F_.setIdentity();
    H_.setZero();
    Q_.setZero();
    R_.setZero();

    buildH();
    buildQ();
    buildR();
}

void MotionModel::update(double dt) {
    // 防止 dt 异常导致模型发散
    dt_ = std::max(1e-4, std::min(dt, 0.2));

    F_.setIdentity();

    // 匀速运动模型：
    // px' = px + vx * dt
    // py' = py + vy * dt
    // pz' = pz + vz * dt
    F_(0, 3) = dt_;
    F_(1, 4) = dt_;
    F_(2, 5) = dt_;

    buildQ();
}

void MotionModel::setProcessNoise(double position_noise, double velocity_noise) {
    position_noise_ = std::max(1e-6, position_noise);
    velocity_noise_ = std::max(1e-6, velocity_noise);
    buildQ();
}

void MotionModel::setMeasurementNoise(double position_measurement_noise) {
    measurement_noise_ = std::max(1e-6, position_measurement_noise);
    buildR();
}

const Eigen::Matrix<double, 6, 6>& MotionModel::getF() const {
    return F_;
}

const Eigen::Matrix<double, 3, 6>& MotionModel::getH() const {
    return H_;
}

const Eigen::Matrix<double, 6, 6>& MotionModel::getQ() const {
    return Q_;
}

const Eigen::Matrix<double, 3, 3>& MotionModel::getR() const {
    return R_;
}

void MotionModel::buildH() {
    H_.setZero();

    // 观测量只有位置：
    // z = [px, py, pz]^T
    H_(0, 0) = 1.0;
    H_(1, 1) = 1.0;
    H_(2, 2) = 1.0;
}

void MotionModel::buildQ() {
    Q_.setZero();

    // 位置噪声：目标位置本身的不确定性
    Q_(0, 0) = position_noise_;
    Q_(1, 1) = position_noise_;
    Q_(2, 2) = position_noise_;

    // 速度噪声：目标速度变化的不确定性
    // dt 越大，速度不确定性影响越明显
    Q_(3, 3) = velocity_noise_ * dt_;
    Q_(4, 4) = velocity_noise_ * dt_;
    Q_(5, 5) = velocity_noise_ * dt_;
}

void MotionModel::buildR() {
    R_.setZero();

    // solver / PnP 给出的三维坐标测量噪声
    R_(0, 0) = measurement_noise_;
    R_(1, 1) = measurement_noise_;
    R_(2, 2) = measurement_noise_;
}