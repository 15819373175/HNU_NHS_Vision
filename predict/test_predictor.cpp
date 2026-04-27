#include <iostream>
#include <chrono>
#include <thread>

#include "predictor.hpp"

using namespace HNU_NHS_Vision::auto_aim;

int main() {
    Predictor predictor;
    predictor.setPredictTime(0.05);

    auto start = std::chrono::steady_clock::now();

    for (int i = 0; i < 20; ++i) {
        TargetMeasurement m;

        double t = i * 0.02;

        m.position = Eigen::Vector3d(1.0 + t, 0.5, 2.0);
        m.timestamp = start + std::chrono::milliseconds(i * 20);
        m.detected = true;
        m.id = 1;
        m.yaw = 0.0;

        TargetState state = predictor.update(m);

        std::cout << "frame " << i << "\n";
        std::cout << "position: " << state.position.transpose() << "\n";
        std::cout << "velocity: " << state.velocity.transpose() << "\n";
        std::cout << "predicted: " << state.predicted_position.transpose() << "\n";
        std::cout << "valid: " << state.valid << "\n\n";
    }

    return 0;
}