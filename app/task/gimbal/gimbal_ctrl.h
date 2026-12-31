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
#include "planner/tracking_differ.h"

namespace Gimbal
{
    // Pitch 为对地俯仰角，Yaw 为 INS 航向角（rad）。Pitch 速度前馈用 rad/s，Yaw 速度由 TD 生成。
    typedef struct {
        float tar_pit;
        float tar_dot_pit;
        float tar_yaw;
        float tar_dot_yaw;  // 保留兼容，不参与 TD 计算。
    }target;
    typedef struct
    {
        ins::data_t *data_;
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
        void ctrl_clc(target cmd_target_);
        void forward_feed();
        void clear();
        // 合成并下发已接入轴的指令，返回限幅后的 Yaw 力矩（N·m）。
        float update();
        void param_set(const controller::pid::pid_para_t pit_pos,
            const controller::pid::pid_para_t pit_speed,
            const controller::smc_param yaw_smc);
        void gimbal_init();
        void gimbal_enable();
        void gimbal_disable();
    private:
        gimbal_ptr gimbal_ptr_{};
        bool initialized_ = false;
        bool enabled_ = false;
        static constexpr float ctrl_freq = 1000.0f;
        planner::tracking_differ yaw_td_{40.0f, 1.0f, ctrl_freq};
        controller::smc yaw_smc_{controller::smc_param{}};
        bool yaw_td_ready_ = false;
        controller::pid pit_speed;
        controller::pid pit_pos;

        float yaw_rate_ = 0.0f;
        float yaw_torque_ = 0.0f, pit_torque_ = 0.0f;
        float yaw_friction_ = 0.0f, pit_gravity_ = 0.0f;
        float yaw_torque_limit_ = 0.0f;
        float pit_torque_limit_ = 0.0f;
        float pit_rate_limit_ = 0.0f;
    };
}




#endif //TROBOT_GIMBAL_CTRL_H
