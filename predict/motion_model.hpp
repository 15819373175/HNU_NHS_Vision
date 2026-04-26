#pragma once

#include <Eigen/Dense>
#include <algorithm>

class MotionModel {
public:
    MotionModel();

    // 根据两帧时间差 dt 更新模型矩阵
    void update(double dt);

    // 参数调优接口
    void setProcessNoise(double position_noise, double velocity_noise);
    void setMeasurementNoise(double position_measurement_noise);

    // 获取矩阵
    const Eigen::Matrix<double, 6, 6>& getF() const;
    const Eigen::Matrix<double, 3, 6>& getH() const;
    const Eigen::Matrix<double, 6, 6>& getQ() const;
    const Eigen::Matrix<double, 3, 3>& getR() const;

private:
    void buildH();
    void buildQ();
    void buildR();

private:
    double dt_;

    // 调参参数
    double position_noise_;
    double velocity_noise_;
    double measurement_noise_;

    // 状态转移矩阵
    // x = [px, py, pz, vx, vy, vz]^T
    Eigen::Matrix<double, 6, 6> F_;

    // 观测矩阵
    // z = [px, py, pz]^T
    Eigen::Matrix<double, 3, 6> H_;

    // 过程噪声矩阵
    Eigen::Matrix<double, 6, 6> Q_;

    // 观测噪声矩阵
    Eigen::Matrix<double, 3, 3> R_;
};