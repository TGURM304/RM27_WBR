//
// Created by klnormal on 12/29/26.
//

#include "gimbal_ctrl.h"
#include "gimbal_config.h"
#include "bsp/sys.h"
#include "bsp/time.h"

#include <algorithm>
#include <cmath>
#include <numbers>

using namespace Gimbal;

#define GIMBAL_TWO_PI (2.0f * std::numbers::pi_v<float>)

namespace {
bool pitch_feedback_valid(const motor::dm::feedback_t &motor) {
    return motor.err == 1 && motor.timestamp != 0 && bsp_time_get_ms() - motor.timestamp <= PIT_FEEDBACK_TIMEOUT_MS &&
           std::isfinite(motor.pos);
}

// SMC 的 set_param 不返回状态，参数被拒绝时也要禁止摩擦前馈单独驱动电机。
bool valid_yaw_param(const controller::smc_param &p) {
    return std::isfinite(p.C) && p.C >= 0.0f && std::isfinite(p.K) && p.K >= 0.0f &&
           std::isfinite(p.epsilon) && p.epsilon >= 0.0f && std::isfinite(p.error_eps) && p.error_eps >= 0.0f &&
           std::isfinite(p.J) && p.J > 0.0f && std::isfinite(p.u_max) && p.u_max > 0.0f &&
           std::isfinite(p.q) && std::isfinite(p.p) && p.q > 0.0f && p.q < p.p;
}
}

gimbal_ctrl::gimbal_ctrl(ins::data_t *data, motor::dji *yaw_motor, motor::dm *pitch_motor)
    : gimbal_ptr_{data, yaw_motor, pitch_motor} {}

// 两轴控制器输出均为 N·m。重新设参时清除旧轨迹、积分和待发送的力矩。
void gimbal_ctrl::param_set(const controller::pid::pid_para_t pit_pos_param,
                            const controller::pid::pid_para_t pit_speed_param,
                            const controller::smc_param yaw_param) {
    pit_pos.init(pit_pos_param);
    pit_speed.init(pit_speed_param);
    pit_rate_limit_ = pit_pos_param.out_limit;
    pit_torque_limit_ = pit_speed_param.out_limit;
    yaw_smc_.set_param(yaw_param, ctrl_freq);
    yaw_torque_limit_ = valid_yaw_param(yaw_param) ? std::min(yaw_param.u_max, YAW_KT * YAW_MAX_CURRENT) : 0.0f;
    clear();
}

// 驱动初始化后保持失能，由任务显式使能。
void gimbal_ctrl::gimbal_init() {
    if (initialized_ || !gimbal_ptr_.data_ || !gimbal_ptr_.yaw_motor_) return;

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

// 只清除计算状态。下次计算以实测航向为 TD 初值，避免从零点起步。
void gimbal_ctrl::clear() {
    yaw_td_ready_ = false;
    yaw_smc_.clear();
    pit_pos.clear();
    pit_speed.clear();
    yaw_rate_ = 0.0f;
    yaw_torque_ = pit_torque_ = 0.0f;
    yaw_friction_ = pit_gravity_ = 0.0f;
}

// 同一帧 INS 反馈用于两轴闭环和后续摩擦补偿。角度 rad，角速度 rad/s。
void gimbal_ctrl::ctrl_clc(target cmd) {
    if (!enabled_) return;

    const auto state = bsp_sys_enter_critical();
    const float yaw = gimbal_ptr_.data_->yaw;
    yaw_rate_ = gimbal_ptr_.data_->gyro[2];
    const float pitch = gimbal_ptr_.data_->pitch;
    const float pitch_rate = gimbal_ptr_.data_->gyro[1];
    bsp_sys_exit_critical(state);

    if (!std::isfinite(yaw) || !std::isfinite(yaw_rate_) || !std::isfinite(cmd.tar_yaw) ||
        (gimbal_ptr_.pitch_motor_ && (!std::isfinite(pitch) || !std::isfinite(pitch_rate) ||
                                      !std::isfinite(cmd.tar_pit) || !std::isfinite(cmd.tar_dot_pit)))) {
        clear();
        return;
    }

    yaw_friction_ = pit_gravity_ = 0.0f;
    if (!yaw_td_ready_) {
        yaw_td_.clear(yaw);
        yaw_td_ready_ = true;
    }
    // 将反馈展开到 TD 目标附近，避免跨 ±π 时 SMC 误差跳变一圈。
    const auto [yaw_target, yaw_target_rate] = yaw_td_.update_limit(cmd.tar_yaw);
    const float yaw_now = yaw_target + std::remainder(yaw - yaw_target, GIMBAL_TWO_PI);
    yaw_torque_ = yaw_smc_.smc_update(yaw_target, yaw_target_rate, 0.0f, yaw_now, yaw_rate_);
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
    const float pitch_target = std::clamp(cmd.tar_pit, std::min(end_a, end_b), std::max(end_a, end_b));
    const float pitch_rate_target = std::clamp(pit_pos.update(pitch, pitch_target, dt) + cmd.tar_dot_pit,
                                               -pit_rate_limit_, pit_rate_limit_);
    pit_torque_ = pit_speed.update(pitch_rate, pitch_rate_target, dt);
}

// RM26 的摩擦补偿幅值为 0.22 A，换算成力矩后与 SMC 输出相加。
void gimbal_ctrl::forward_feed() {
    yaw_friction_ = YAW_KT * 0.22f * std::tanh(1.5f * yaw_rate_);
    pit_gravity_ = 0.0f;  // RM26 无重力补偿参数，待标定（N·m）。
}

// 合成两轴力矩，更新 DJI 发送缓冲并下发达妙 MIT 纯力矩命令。返回 Yaw 指令力矩（N·m）。
float gimbal_ctrl::update() {
    if (!enabled_) return 0.0f;

    const float yaw_torque = std::clamp(yaw_torque_ + yaw_friction_, -yaw_torque_limit_, yaw_torque_limit_);
    const float yaw_current = yaw_torque / YAW_KT;
    gimbal_ptr_.yaw_motor_->update(yaw_current * (YAW_MAX_CMD / YAW_MAX_CURRENT));
    if (!gimbal_ptr_.pitch_motor_) return yaw_torque;

    // 4310 的 MIT 力矩编码向下取整，负端预留一个量化步长，保证解码后也在限幅内。
    const float step = 2.0f * gimbal_ptr_.pitch_motor_->get_param()->t_max / 4095.0f;
    float pit_torque = std::clamp(PIT_DIRECTION * (pit_torque_ + pit_gravity_),
                                  std::min(0.0f, step - pit_torque_limit_), pit_torque_limit_);
    // 底盘倾斜时 INS 俯仰角与关节角不同，行程端点按电机反馈禁止继续向外施力。
    const auto motor = gimbal_ptr_.pitch_motor_->state();
    if (!pitch_feedback_valid(motor) ||
        (motor.pos <= PIT_LIMIT_MIN && pit_torque < 0.0f) || (motor.pos >= PIT_LIMIT_MAX && pit_torque > 0.0f)) {
        pit_pos.clear();
        pit_speed.clear();
        pit_torque_ = 0.0f;
        pit_torque = 0.0f;
    }
    gimbal_ptr_.pitch_motor_->control(0.0f, 0.0f, 0.0f, 0.0f, pit_torque);
    return yaw_torque;
}
