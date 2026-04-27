#pragma once

#include <Eigen/Dense>

namespace HNU_NHS_Vision::auto_aim {

class KalmanFilter {
public:
    KalmanFilter();

    void init(const Eigen::Matrix<double, 6, 1>& x0,
              const Eigen::Matrix<double, 6, 6>& P0);

    void predict(const Eigen::Matrix<double, 6, 6>& F,
                 const Eigen::Matrix<double, 6, 6>& Q);

    void update(const Eigen::Vector3d& z,
                const Eigen::Matrix<double, 3, 6>& H,
                const Eigen::Matrix<double, 3, 3>& R);

    const Eigen::Matrix<double, 6, 1>& state() const;
    const Eigen::Matrix<double, 6, 6>& covariance() const;

private:
    Eigen::Matrix<double, 6, 1> x_;
    Eigen::Matrix<double, 6, 6> P_;
    bool initialized_;
};

}