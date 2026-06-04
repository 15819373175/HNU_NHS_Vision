#include "predictor.hpp"
#include "solver_predictor_adapter.hpp"

#include <chrono>
#include <iostream>

using namespace HNU_NHS_Vision::auto_aim;

int main() {
    Predictor predictor("configs/standard3.yaml");

    Armor armor;
    armor.pos = Eigen::Vector3d(1.0, 2.0, 3.0);
    armor.yaw = 0.0f;
    armor.timestamp = std::chrono::steady_clock::now();
    armor.id = 1;
    armor.is_ok = true;

    Target target = makeTargetFromArmor(armor);

    if (!predictor.initialized()) {
        predictor.init(target);
    }

    TargetState state = predictor.update(target, 0.02);

    std::cout << "input position: "
              << target.armor.position.transpose()
              << std::endl;

    std::cout << "filter position: "
              << state.position.transpose()
              << std::endl;

    std::cout << "velocity: "
              << state.velocity.transpose()
              << std::endl;

    return 0;
}