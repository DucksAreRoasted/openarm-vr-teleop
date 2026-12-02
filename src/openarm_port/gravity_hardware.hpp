#pragma once

#include <controller/gravity_comp.hpp>
#include <openarm/damiao_motor/dm_motor_constants.hpp>
#include <openarm/damiao_motor/dm_motor_device.hpp>
#include <array>
#include <cstdint>
#include <vector>

inline constexpr std::array<openarm::damiao_motor::MotorType, 7> kGravityArmMotorTypes{
    openarm::damiao_motor::MotorType::DM8009, openarm::damiao_motor::MotorType::DM8009,
    openarm::damiao_motor::MotorType::DM4340, openarm::damiao_motor::MotorType::DM4340,
    openarm::damiao_motor::MotorType::DM4310, openarm::damiao_motor::MotorType::DM4310,
    openarm::damiao_motor::MotorType::DM4310};
inline constexpr std::array<uint32_t, 7> kGravityArmMotorTx{0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07};
inline constexpr std::array<uint32_t, 7> kGravityArmMotorRx{0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17};

// Register only installed motors. All vendor enable/refresh/disable calls and
// the shared feedback guard then operate on exactly the same hardware set.
template <class Arm>
void initialize_gravity_motors(Arm& arm, const GravityModel& model, const std::string& side) {
    using openarm::damiao_motor::MotorType;
    arm.init_arm_motors({kGravityArmMotorTypes.begin(), kGravityArmMotorTypes.end()},
                        {kGravityArmMotorTx.begin(), kGravityArmMotorTx.end()},
                        {kGravityArmMotorRx.begin(), kGravityArmMotorRx.end()});
    if (gripper_present_for(model, side)) {
        arm.init_gripper_motor(MotorType::DM4310, 0x08, 0x18);
    }
    arm.set_callback_mode_all(openarm::damiao_motor::CallbackMode::STATE);
}

template <class Arm>
void initialize_single_joint_motor(Arm& arm, size_t joint) {
    arm.init_arm_motors({kGravityArmMotorTypes.at(joint)}, {kGravityArmMotorTx.at(joint)},
                        {kGravityArmMotorRx.at(joint)});
    arm.set_callback_mode_all(openarm::damiao_motor::CallbackMode::STATE);
}
