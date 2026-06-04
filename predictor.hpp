#pragma once

#include "types.hpp"

#include <Eigen/Dense>

#include <memory>
#include <string>

namespace HNU_NHS_Vision::auto_aim {

class Predictor {
public:
    explicit Predictor(const std::string& config_path);
    ~Predictor();

    void init(const Target& target);
    TargetState predict(const Target& target, double dt);
    TargetState update(const Target& target, double dt);

    bool initialized() const;
    const Eigen::VectorXd& state() const;
    const Eigen::MatrixXd& covariance() const;

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace HNU_NHS_Vision::auto_aim