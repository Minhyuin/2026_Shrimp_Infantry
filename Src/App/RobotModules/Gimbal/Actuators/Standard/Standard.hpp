#pragma once

#include "Gimbal.hpp"

#include "sdkconfig.h"

#include "IMotor.hpp"

#include "LPF.hpp"

#include "TxPacket.hpp"
#include "RxPacket.hpp"
#include "PacketImpl.hpp"

namespace GIMBAL {

union Motors_u {
    struct {
        PINYMOTOR::IMotor *pitch;
        PINYMOTOR::IMotor *yaw;
    };
    PINYMOTOR::IMotor *_[2];
};

union States_u {
    struct {
        float pos;
        float vel;
        float torq;
    };
    float _[2];
};

class ChassisCtrlTxPacket : public COMM::TxPacket<COMM::ChassisCtrlPacketType> {
    void transmit(uint8_t *_buf, uint16_t _len) final;
};

class ChassisResetACKTxPcket : public COMM::TxPacket<COMM::SyncACKPacket> {
    friend class Standard;
    ChassisResetACKTxPcket() : TxPacket() { stop(); }; // manual invocation
    void transmit(uint8_t *_buf, uint16_t _len) final;
};

class ChassisResetNoticeRxPacket
        : public COMM::RxPacket<COMM::SyncNoticePacket, 1> {
    friend class Standard;
    ChassisResetNoticeRxPacket()
    {
        registerCallback();
        stop();
    } // manual invocation
    void registerCallback() final;
};

class Standard : public Gimbal {
public:
    static constexpr float PITCH_LAUNCH_ANG = 6.25825691f;
    static constexpr float YAW_LAUNCH_ANG = 4.74211359f;

    static constexpr float PITCH_MOTOR_FREQ = 500.f;
    static constexpr float YAW_MOTOR_FREQ = 500.f;

    // "REVERSE flag" is true when imu and motor have different direction
    static constexpr bool PITCH_REVERSE = false;
    static constexpr bool YAW_REVERSE = true;

    Standard();

    PINYMOTOR::IMotor *pitch() const;
    PINYMOTOR::IMotor *yaw() const;

    void ctrlPitchSmooth(PID *_angPID, PID *_velPID, float _pos, float _step);
    void ctrlPitch(PID *_angPID, PID *_velPID, float _pos);

    void ctrlYawSmooth(PID *_angPID, PID *_velPID, float _pos, float _step);
    void ctrlYaw(PID *_angPID, PID *_velPID, float _pos);

    void stop();
    void enter();
    void update(void *_param);

    float ctrlYawAng() const { return ctrlYawAng_; }
    float baseYawAng() const { return baseYawAng_; }

    bool updateCtrlYawZero(float _chassisYaw);

    void loadResetState(bool _state);

    FILTER::LPF outFilrPitch{ PITCH_MOTOR_FREQ, 4.f };
    FILTER::LPF outFilrYaw{ YAW_MOTOR_FREQ, 3.f };

private:
    void updateCtrlYaw();
    void updateBaseYaw();

    Motors_u motors_;

    ChassisCtrlTxPacket chassisCtrlTxPacket_;
    ChassisResetACKTxPcket chassisResetACKTxPcket_;
    ChassisResetNoticeRxPacket chassisResetNoticeRxPacket_;

    FILTER::LPF outFilrPitch_{ PITCH_MOTOR_FREQ, 1000.f };
    FILTER::LPF outFilrYaw_{ YAW_MOTOR_FREQ, 1000.f };

    float ctrlYawAng_ = 0.f; // be-ctrled-Joint's ang in earth
    float constImuToChassisZeroArc_ =
            0.f; // be-ctrled-Joint to base mapping arc

    float baseYawAng_ = 0.f; // J0's ang in earth
};

} // namespace GIMBAL
