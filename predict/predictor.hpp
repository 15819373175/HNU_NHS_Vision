#pragma once

#include "motion_model.hpp"
#include "kalman_filter.hpp"
#include "predict_types.hpp"

namespace HNU_NHS_Vision::auto_aim {

class Predictor {
public:
    Predictor();

    TargetState update(const TargetMeasurement& measurement);

    void reset();

    void setPredictTime(double predict_time);
    void setMaxLostTime(double max_lost_time);

private:
    void initFilter(const TargetMeasurement& measurement);

private:
    MotionModel model_;
    KalmanFilter kf_;

    bool initialized_;
    int current_id_;

    std::chrono::steady_clock::time_point last_timestamp_;

    double predict_time_;
    double max_lost_time_;
    double lost_time_;
};

}