#pragma once

#include "Standard.hpp"
#include "FSMState.hpp"
#include "StmLog.hpp"

#include "MotorCommonMacros.hpp"

namespace GIMBAL {

class LaunchState : public FSMState<FSMState_e> {
    static constexpr uint16_t MAX_LAUNCH_TIME = 1000; // 3s

    static constexpr float PITCH_LAUNCH_ANG_DEADBAND = 0.1f;
    static constexpr float YAW_LAUNCH_ANG_DEADBAND = 0.1f;

    static constexpr float PITCH_LAUNCH_STEP = 0.08f;
    static constexpr float YAW_LAUNCH_STEP = 0.05f;

public:
    LaunchState(Standard *_gimbal)
            : FSMState<FSMState_e>(FSMState_e::LAUNCH), gimbal_(_gimbal)
    {
    }

    void enter() final
    {
        launchTotalTime_ = 0;
        launchFinishTime_ = 0;

        cmdMotorPitchAng_ = 0.f;
        cmdMotorYawAng_ = 0.f;

        gimbal_->enter();

        LOG::info("GimbalLaunch", "enter");
    }

    void run() final
    {
        // determine if the target position (0) has been reached
        launchTotalTime_++;

        float pitchAng = gimbal_->pitch()->posNorm();
        float yawAng = gimbal_->yaw()->posNorm();

        if (std::fabs(PINYMOTOR::getMinorArc(0, pitchAng)) <
                    PITCH_LAUNCH_ANG_DEADBAND &&
            std::fabs(PINYMOTOR::getMinorArc(0, yawAng)) <
                    YAW_LAUNCH_ANG_DEADBAND) {
            launchFinishTime_++;
        } else {
            launchFinishTime_ = 0;
        }

        // ctrl (smooth)
        // gimbal_->ctrlPitchSmooth(cmdMotorPitchAng_, PITCH_LAUNCH_STEP);
        // gimbal_->ctrlYawSmooth(cmdMotorYawAng_, YAW_LAUNCH_STEP);
        gimbal_->ctrlPitch(cmdMotorPitchAng_);
        gimbal_->ctrlYaw(cmdMotorYawAng_);
    }

    void exit() final
    {
        finishLaunching_ = true;
        gimbal_->loadResetState(true);

        LOG::info("GimbalLaunch", "exit");
    }

    FSMState_e checkChange() final
    {
        if (gimbal_->msg.state == FSMState_e::STOP)
            return FSMState_e::STOP;
        else if (launchFinishTime_ > MAX_LAUNCH_TIME)
            return FSMState_e::RUN;
        else
            return FSMState_e::LAUNCH;
    }

private:
    Standard *gimbal_;

    float cmdMotorPitchAng_;
    float cmdMotorYawAng_;

    uint16_t launchTotalTime_ = 0; // ms
    uint16_t launchFinishTime_ = 0;
    bool finishLaunching_ = false;
};

} // namespace GIMBAL
