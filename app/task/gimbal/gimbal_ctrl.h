//
// Created by klnormal on 12/29/26.
//

#ifndef TROBOT_GIMBAL_CTRL_H
#define TROBOT_GIMBAL_CTRL_H

#include "controller/pid.h"
#include "controller/slidingmodec.h"
#include "ins/ins.h"
#include "motor/dji.h"
#include "motor/dm.h"

namespace Gimbal
{
    typedef struct
    {
        ins::data_t *ins_;
        motor::dji *yaw_motor_;
        motor::dm *pitch_motor_;
    }gimbal_ptr;
    class gimbal_ctrl
    {
    public:
        gimbal_ctrl() = default;
        // pitch_motor_ 为 nullptr 时仅控制 Yaw，4310 由任务单独管理。
        gimbal_ctrl(ins::data_t *data_, motor::dji *yaw_motor_, motor::dm *pitch_motor_);
        // gimbal_init → param_set → gimbal_enable 后，每 1 ms 依次调用 ctrl_clc、forward_feed、update。
        // 两轴目标角度为 rad，Yaw 目标角速度为 rad/s，角加速度由 SMC 差分。
        void ctrl_clc(float tar_pit, float tar_yaw, float tar_dot_yaw);
        void forward_feed();
        void clear();
        void update();
        void param_set(controller::pid::pid_para_t pit_pos,
            controller::pid::pid_para_t pit_speed,
            controller::smc_param yaw_smc);
        void gimbal_init();
        void gimbal_enable();
        void gimbal_disable();
        gimbal_ptr gimbal_ptr_{};
        float yaw_torque_ = 0.0f;
    private:
        bool initialized_ = false;
        bool enabled_ = false;
        controller::smc yaw_smc_{controller::smc_param{}};
        controller::pid pit_speed;
        controller::pid pit_pos;

        float yaw_rate_ = 0.0f;
        float pit_torque_ = 0.0f;
        float yaw_friction_ = 0.0f;
        float yaw_torque_limit_ = 0.0f;
    };
}




#endif //TROBOT_GIMBAL_CTRL_H
