#pragma once
#include "Omni.hpp"
#include "FSMState.hpp"
#include "StmLog.hpp"

#include "TxPacket.hpp"
#include "RxPacket.hpp"

#include "Bsp_can.hpp"

namespace CHASSIS {


class ChassisResetNoticeTxPacket
        : public COMM::TxPacket<COMM::SyncNoticePacket> {
    friend class StopState; // only StopState can call this
    ChassisResetNoticeTxPacket() : TxPacket(500.f) {}
    void transmit(uint8_t *_buf, uint16_t _len) final
    {
        Can::instance().transmitData(&HCAN1, uid(), _buf, _len);
    }
};

class ChassisResetACKRxPcket : public COMM::RxPacket<COMM::SyncACKPacket, 1> {
    friend class StopState;
    ChassisResetACKRxPcket() { registerCallback(); }
    void registerCallback() final
    {
        Can::instance().registerCallback(
                &HCAN1, uid(), [this](const uint8_t *_rxBuf) {
                    xQueueSendFromISR(this->queue_, _rxBuf, nullptr);
                });
        LOG::info("ChassisResetACKRxPcket",
                  " Receive cb registered, uid:0x%hx \n", uid());
    }
};

class StopState : public FSMState<FSMState_e> {
public:
    StopState(Omni *_chassis)
            : FSMState<FSMState_e>(FSMState_e::STOP), chassis_(_chassis)
    {
    }

    void enter() final { LOG::info("ChassisStop", " enter"); }

    void run() final
    {
        if (chassisResetACKRxPcket_.receive()) {
            chassisResetNoticeTxPacket_.stop();
        }
        chassis_->stop();
    }

    void exit() final { LOG::info("ChassisStop", " exit"); }


    FSMState_e checkChange() final
    {
        if (chassis_->msg.state == FSMState_e::STOP)
            return FSMState_e::STOP;
        else if (chassis_->msg.state == FSMState_e::IDLE &&
                 chassis_->isGimbalReset())
            return FSMState_e::IDLE;
        else
            return FSMState_e::STOP;
    }

private:
    Omni *chassis_;

    ChassisResetNoticeTxPacket chassisResetNoticeTxPacket_;
    ChassisResetACKRxPcket chassisResetACKRxPcket_;
};
} // namespace CHASSIS
