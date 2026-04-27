#include "predictor.hpp"

#include <algorithm>

namespace HNU_NHS_Vision::auto_aim {

Predictor::Predictor()
    : initialized_(false),
      current_id_(-1),
      predict_time_(0.05),
      max_lost_time_(0.3),
      lost_time_(0.0) {}

void Predictor::reset() {
    initialized_ = false;
    current_id_ = -1;
    lost_time_ = 0.0;
}

void Predictor::setPredictTime(double predict_time) {
    predict_time_ = std::max(0.0, predict_time);
}

void Predictor::setMaxLostTime(double max_lost_time) {
    max_lost_time_ = std::max(0.0, max_lost_time);
}

void Predictor::initFilter(const TargetMeasurement& measurement) {
    Eigen::Matrix<double, 6, 1> x0;
    x0 << measurement.position.x(),
          measurement.position.y(),
          measurement.position.z(),
          0.0,
          0.0,
          0.0;

    Eigen::Matrix<double, 6, 6> P0;
    P0.setIdentity();

    // 初始位置比较可信，速度未知，所以速度协方差稍大
    P0(0, 0) = 0.1;
    P0(1, 1) = 0.1;
    P0(2, 2) = 0.1;
    P0(3, 3) = 10.0;
    P0(4, 4) = 10.0;
    P0(5, 5) = 10.0;

    kf_.init(x0, P0);

    initialized_ = true;
    current_id_ = measurement.id;
    last_timestamp_ = measurement.timestamp;
    lost_time_ = 0.0;
}

TargetState Predictor::update(const TargetMeasurement& measurement) {
    TargetState result;
    result.id = measurement.id;
    result.yaw = measurement.yaw;

    if (!measurement.detected) {
        if (!initialized_) {
            result.valid = false;
            return result;
        }

        double dt = 0.02;
        model_.update(dt);
        kf_.predict(model_.getF(), model_.getQ());

        lost_time_ += dt;

        if (lost_time_ > max_lost_time_) {
            reset();
            result.valid = false;
            return result;
        }
    } else {
        if (!initialized_ || measurement.id != current_id_) {
            initFilter(measurement);
        } else {
            double dt = std::chrono::duration<double>(
                measurement.timestamp - last_timestamp_
            ).count();

            dt = std::max(1e-4, std::min(dt, 0.2));

            model_.update(dt);

            kf_.predict(model_.getF(), model_.getQ());
            kf_.update(measurement.position, model_.getH(), model_.getR());

            last_timestamp_ = measurement.timestamp;
            lost_time_ = 0.0;
        }
    }

    const auto& x = kf_.state();

    result.position = Eigen::Vector3d(x(0), x(1), x(2));
    result.velocity = Eigen::Vector3d(x(3), x(4), x(5));
    result.predicted_position = result.position + result.velocity * predict_time_;
    result.valid = initialized_;

    return result;
}

}