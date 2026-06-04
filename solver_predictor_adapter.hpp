#pragma once

#include "types.hpp"
#include "solver.hpp"

namespace HNU_NHS_Vision::auto_aim {

inline Target makeTargetFromArmor(const Armor& armor) {
    Target target;

    target.armor.position = armor.pos;
    target.armor.rotation = Eigen::Vector3d::Zero();
    target.armor.yaw = armor.yaw;
    target.armor.reprojection_error = 0.0f;

    target.armor.type = ArmorType::small;
    target.armor.name = ArmorName::one;

    target.track_id = armor.id;
    target.lost_count = 0;
    target.last_seen = armor.timestamp;

    if (armor.is_ok) {
        target.state = TrackerState::DETECTING;
    } else {
        target.state = TrackerState::LOST;
    }

    return target;
}

} // namespace HNU_NHS_Vision::auto_aim