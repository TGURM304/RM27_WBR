//
// Created by klnormal on 12/29/26.
//

#include "gimbal_ctrl.h"
#include "gimbal_config.h"
#include "bsp/sys.h"
#include "bsp/time.h"

#include <algorithm>
#include <cmath>

using namespace Gimbal;

namespace {
bool pitch_feedback_valid(const motor::dm::feedback_t &motor) {
    return motor.err == 1 && motor.timestamp != 0 && bsp_time_get_ms() - motor.timestamp <= PIT_FEEDBACK_TIMEOUT_MS &&
           std::isfinite(motor.pos);
}
}

gimbal_ctrl::gimbal_ctrl(ins::data_t *data, motor::dji *yaw_motor, motor::dm *pitch_motor)
    : gimbal_ptr_{data, yaw_motor, pitch_motor} {}

// 两轴控制器输出均为 N·m。重新设参时清除差分历史、积分和待发送的力矩。
void gimbal_ctrl::param_set(const controller::pid::pid_para_t pit_pos_param,
                            const controller::pid::pid_para_t pit_speed_param,
                            const controller::smc_param yaw_param) {
    pit_pos.init(pit_pos_param);
    pit_speed.init(pit_speed_param);
    yaw_smc_.set_param(yaw_param, ctrl_freq);
    // SMC 拒绝参数时也禁止摩擦前馈单独驱动电机。
    yaw_torque_limit_ = yaw_smc_.configured() ? std::min(yaw_param.u_max, YAW_KT * YAW_MAX_CURRENT) : 0.0f;
    clear();
}

// 驱动初始化后保持失能，由任务显式使能。
void gimbal_ctrl::gimbal_init() {
    if (initialized_ || !gimbal_ptr_.ins_ || !gimbal_ptr_.yaw_motor_) return;

    gimbal_ptr_.yaw_motor_->init();
    gimbal_ptr_.yaw_motor_->disable();
    if (auto *pitch = gimbal_ptr_.pitch_motor_) {
        pitch->init();
        pitch->disable();
    }
    initialized_ = true;
}

void gimbal_ctrl::gimbal_enable() {
    if (!initialized_ || enabled_) return;

    gimbal_ptr_.yaw_motor_->enable();
    if (auto *pitch = gimbal_ptr_.pitch_motor_) pitch->enable();
    enabled_ = true;
}

void gimbal_ctrl::gimbal_disable() {
    if (!initialized_) return;
    auto *pitch = gimbal_ptr_.pitch_motor_;
    if (!enabled_) {
        // 失能帧可能丢失，4310 仍报告使能时补发失能命令。
        if (pitch && pitch_feedback_valid(pitch->state())) pitch->disable();
        return;
    }

    enabled_ = false;
    gimbal_ptr_.yaw_motor_->disable();
    if (pitch) pitch->disable();
    clear();
}

void gimbal_ctrl::clear() {
    yaw_smc_.clear();
    pit_pos.clear();
    pit_speed.clear();
    yaw_rate_ = 0.0f;
    yaw_torque_ = pit_torque_ = 0.0f;
    yaw_friction_ = 0.0f;
}

// 同一帧 INS 反馈用于两轴闭环和后续摩擦补偿。角度 rad，角速度 rad/s。
void gimbal_ctrl::ctrl_clc(float tar_pit, float tar_yaw, float tar_dot_yaw) {
    if (!enabled_) return;

    const auto state = bsp_sys_enter_critical();
    const float yaw = gimbal_ptr_.ins_->yaw;
    yaw_rate_ = gimbal_ptr_.ins_->gyro[2];
    const float pitch = gimbal_ptr_.ins_->pitch;
    const float pitch_rate = gimbal_ptr_.ins_->gyro[1];
    bsp_sys_exit_critical(state);

    if (!std::isfinite(yaw) || !std::isfinite(yaw_rate_) ||
        !std::isfinite(tar_yaw) || !std::isfinite(tar_dot_yaw) ||
        (gimbal_ptr_.pitch_motor_ && (!std::isfinite(pitch) || !std::isfinite(pitch_rate) ||
                                      !std::isfinite(tar_pit)))) {
        clear();
        return;
    }

    yaw_friction_ = 0.0f;
    yaw_torque_ = yaw_smc_.smc_update(tar_yaw, tar_dot_yaw, yaw, yaw_rate_);
    if (!gimbal_ptr_.pitch_motor_) return;

    // 只用编码器剩余行程约束对地目标，避免将底盘倾角当成关节角误差。
    constexpr float dt = 1.0f / ctrl_freq;
    const auto motor = gimbal_ptr_.pitch_motor_->state();
    if (!pitch_feedback_valid(motor)) {
        pit_pos.clear();
        pit_speed.clear();
        pit_torque_ = 0.0f;
        return;
    }
    const float end_a = pitch + PIT_DIRECTION * (PIT_LIMIT_MIN - motor.pos);
    const float end_b = pitch + PIT_DIRECTION * (PIT_LIMIT_MAX - motor.pos);
    const float pitch_target = std::clamp(tar_pit, std::min(end_a, end_b), std::max(end_a, end_b));
    const float pitch_rate_target = pit_pos.update(pitch, pitch_target, dt);
    pit_torque_ = pit_speed.update(pitch_rate, pitch_rate_target, dt);
}

// 平滑库仑摩擦与黏性摩擦补偿，单位 N·m。
void gimbal_ctrl::forward_feed() {
    if (!enabled_) return;
    yaw_friction_ = YAW_FRICTION_NM * std::tanh(YAW_FRICTION_SLOPE * yaw_rate_) + YAW_VISCOUS * yaw_rate_;
}

void gimbal_ctrl::update() {
    if (!enabled_) return;
    const float yaw_torque = std::clamp(yaw_torque_ + yaw_friction_, -yaw_torque_limit_, yaw_torque_limit_);
    const float yaw_current = yaw_torque / YAW_KT;
    gimbal_ptr_.yaw_motor_->update(yaw_current * (YAW_MAX_CMD / YAW_MAX_CURRENT));

    // Pitch 保留串级 PID 计算，调试期间仅下发零力矩。
    if (auto *pitch = gimbal_ptr_.pitch_motor_) pitch->control(0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
}
