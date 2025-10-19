#pragma once

#include "Standard.hpp"
#include "FSMState.hpp"
#include "StmLog.hpp"

#include "TxPacket.hpp"
#include "RxPacket.hpp"

#include "Bsp_can.hpp"
namespace GIMBAL {

class ChassisResetACKTxPcket : public COMM::TxPacket<COMM::SyncACKPacket> {
    friend class StopState;                     // only StopState can call this
    ChassisResetACKTxPcket() : TxPacket(-1) {}; // Non-cyclic transmission
    void transmit(uint8_t *_buf, uint16_t _len) final
    {
        Can::instance().transmitData(&HCAN1, uid(), _buf, _len);
    }
};

class ChassisResetNoticeRxPacket
        : public COMM::RxPacket<COMM::SyncNoticePacket, 1> {
    friend class StopState;
    ChassisResetNoticeRxPacket() { registerCallback(); }
    void registerCallback() final
    {
        Can::instance().registerCallback(
                &HCAN1, uid(), [this](const uint8_t *_rxBuf) {
                    xQueueSendFromISR(this->queue_, _rxBuf, nullptr);
                });
        LOG::info("ChassisResetNoticeRxPacket",
                  " Receive cb registered, uid:0x%hx \n", uid());
    }
};

class StopState : public FSMState<FSMState_e> {
public:
    StopState(Standard *_gimbal)
            : FSMState<FSMState_e>(FSMState_e::STOP), gimbal_(_gimbal)
    {
    }

    void enter() final
    {
        gimbal_->outFilrYaw.reset();
        gimbal_->outFilrPitch.reset();
        gimbal_->loadResetState(false);

        LOG::info("GimbalStop", "enter");
    }

    void run() final
    {
        if (chassisResetNoticeRxPacket_.receive()) {
            gimbal_->updateCtrlYawZero();
            if (gimbal_->isConfirmYawZero) {
                chassisResetACKTxPcket_.send();
            }
        }
        gimbal_->stop();
    }

    void exit() final { LOG::info("GimbalStop", "exit"); }

    FSMState_e checkChange() final
    {
        if (gimbal_->msg.state == FSMState_e::STOP)
            return FSMState_e::STOP;
        else if (gimbal_->msg.state == FSMState_e::RUN)
            return FSMState_e::LAUNCH;
        else
            return FSMState_e::STOP;
    }

private:
    Standard *gimbal_;

    ChassisResetACKTxPcket chassisResetACKTxPcket_;
    ChassisResetNoticeRxPacket chassisResetNoticeRxPacket_;
};

} // namespace GIMBAL
