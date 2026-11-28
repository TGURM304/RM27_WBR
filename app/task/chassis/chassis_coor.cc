//
// Created by KLnormal on 2026/11/9.
//

#include "chassis_coor.h"
#include "chassis_data_conifg.h"
#include "bsp/time.h"
#include "math/matrix.h"
#include <algorithm>
#include <cmath>

using namespace Coordinator;

namespace {
float wheel_mount_rate(const Observer::leg_data& leg, const Observer::joints& big_joint)
{
    const float sin_phi = std::sin(leg.leg_phi);
    const float cos_phi = std::cos(leg.leg_phi);
    const float ag_x = LEG_LEN_AG * std::cos(big_joint.pos_);
    const float ag_y = LEG_LEN_AG * std::sin(big_joint.pos_);
    const float gw_x = leg.leg_len * cos_phi - ag_x;
    const float gw_y = leg.leg_len * sin_phi - ag_y;

    // GW = AW − AG，角速度为 (GW × dGW/dt) / |GW|²。
    const float tangent_speed = leg.leg_len * leg.leg_phi_dot;
    const float gw_vx = leg.leg_len_dot * cos_phi - tangent_speed * sin_phi + ag_y * big_joint.vel_;
    const float gw_vy = leg.leg_len_dot * sin_phi + tangent_speed * cos_phi - ag_x * big_joint.vel_;
    return (gw_x * gw_vy - gw_y * gw_vx) / (LEG_LEN_GW * LEG_LEN_GW);
}

float wheel_relative_velocity(const Observer::leg_data& leg, const Observer::body_posture& posture,
                              const math::matrix<3, 3>& body_to_level)
{
    const float cos_phi = std::cos(leg.leg_phi), sin_phi = std::sin(leg.leg_phi);
    const float x = leg.leg_len * cos_phi, z = -leg.leg_len * sin_phi;
    const float tangent_speed = leg.leg_len * leg.leg_phi_dot;

    // 机体 X 向前、Z 向上。左右安装点的横向偏置在轮轴中心平均时相消。
    const math::matrix<3, 1> relative_velocity{
        leg.leg_len_dot * cos_phi - tangent_speed * sin_phi + posture.body_gyro_pitch * z,
        posture.body_gyro_yaw * x - posture.body_gyro_roll * z,
        -leg.leg_len_dot * sin_phi - tangent_speed * cos_phi - posture.body_gyro_pitch * x
    };
    return (body_to_level * relative_velocity)[0];
}

float body_velocity_clc(const chassis_basedata& chassis, const leg_data& left_leg, const leg_data& right_leg)
{
    const auto& posture = chassis.body;
    // 水平坐标系随航向转动，X 轴沿机头的水平投影。

    const auto body_to_level = math::matrix<3, 3>::rot_euler(
        posture.body_roll, posture.body_theta, 0.0f);

    const float left_mount_rate = wheel_mount_rate(left_leg, chassis.j3);
    const float right_mount_rate = wheel_mount_rate(right_leg, chassis.j2);
    const float body_axle_rate = posture.body_gyro_pitch;
    const float vel_wheel_left = WHEEL_RADIUS * (chassis.motor_left.angular_velocity + left_mount_rate + body_axle_rate);
    const float vel_wheel_right = WHEEL_RADIUS * (chassis.motor_right.angular_velocity + right_mount_rate + body_axle_rate);
    const float vel_wheel = 0.5f * (vel_wheel_left + vel_wheel_right);
    const float relative_left = wheel_relative_velocity(left_leg, posture, body_to_level);
    const float relative_right = wheel_relative_velocity(right_leg, posture, body_to_level);
    const float relative_vel = 0.5f * (relative_left + relative_right);
    const float body_vel = vel_wheel - relative_vel;
    return body_vel;
}

float wrap_angle(float angle) {
    return atan2f(sinf(angle), cosf(angle));
}

float support_scale(float theta) {
    const float t = std::clamp((fabsf(theta) - LEG_SUPPORT_FADE_START) /
                              (LEG_SUPPORT_FADE_END - LEG_SUPPORT_FADE_START), 0.0f, 1.0f);
    return (1.0f - t) * (1.0f - t) * (1.0f + 2.0f * t);
}
}

void chassis_coor::chassis_observer()
{
    //更新电机和IMU信息
    base_data_observer_->chassis_tick();
    base_.update_data(base_data_observer_->get_chassis_data());
    const auto& b = base_.get_data();

    //腿部数据处理
    left_leg_observer_->leg_tick(b.j4.pos_, b.j3.pos_, b.j1.pos_, b.j2.pos_);
    if (right_leg_observer_ != left_leg_observer_)
        right_leg_observer_->leg_tick(b.j4.pos_, b.j3.pos_, b.j1.pos_, b.j2.pos_);
    const auto left = left_leg_observer_->get_leg_data().first;
    const auto right = right_leg_observer_->get_leg_data().second;
    processed_data next{};

    //腿控制和LQR控制所需要用到的状态均存在chassis_变量中
    //更新LQR状态
    next.lqr_state.x = (b.motor_left.total_angle+b.motor_right.total_angle)*WHEEL_RADIUS/2;
    next.lqr_state.theta = b.body.body_theta;
    next.lqr_state.dot_theta = b.body.body_gyro_pitch;
    next.lqr_state.left_theta = left.leg_phi-PI/2;
    next.lqr_state.dot_left_theta = left.leg_phi_dot;
    next.lqr_state.right_theta = right.leg_phi-PI/2;
    next.lqr_state.dot_right_theta = right.leg_phi_dot;
    next.lqr_state.phi = b.body.body_phi;
    next.lqr_state.dot_phi = b.body.body_gyro_yaw;

    //更新腿状态
    next.left_leg_state = {left.leg_phi, left.leg_phi_dot, left.leg_len, left.leg_len_dot};
    next.right_leg_state = {right.leg_phi, right.leg_phi_dot, right.leg_len, right.leg_len_dot};
    if (fsm_.ctrl == E_STAND || driving_mode()) {
        next.lqr_state.dot_x = body_velocity_clc(b, left, right);
        const float encoder_velocity = 0.5f * (b.motor_left.linear_velocity + b.motor_right.linear_velocity);
        // 与速度使用同一补偿：S_body = S_encoder − ∫(v_encoder − v_body)dt。
        if (leg_motion_ready_)
            leg_motion_distance_ += (encoder_velocity - next.lqr_state.dot_x) * (1.0f / 1000.0f);
        leg_motion_ready_ = true;
    }
    next.lqr_state.x -= leg_motion_distance_;
    chassis_.update_data(next);
    body_omega_clc();
    support_observer();
    slip_norm();
    if (fsm_.slip_.confidence >= SLIP_KF_CONFIDENCE_ENTER) kalman_slipping_ = true;
    else if (fsm_.slip_.confidence <= SLIP_KF_CONFIDENCE_EXIT) kalman_slipping_ = false;
    const float q_vv = kalman_slipping_ ? SLIP_KF_Q_VEL : CHASSIS_KF_Q_VEL;
    const float q_aa = kalman_slipping_ ? SLIP_KF_Q_ACC : CHASSIS_KF_Q_ACC;
    const float r_vv = kalman_slipping_ ? SLIP_KF_R_VEL : CHASSIS_KF_R_VEL;
    const float r_aa = kalman_slipping_ ? SLIP_KF_R_ACC : CHASSIS_KF_R_ACC;
    kalman_vel_observer_.kalman_clc(b.body.body_x_acc,
        fsm_.slip_.left_hip_vel, fsm_.slip_.right_hip_vel, q_vv, q_aa, r_vv, r_aa);
    if (kalman_slipping_ && (fsm_.ctrl == E_STAND || driving_mode())) {
        const auto body_to_level = math::matrix<3, 3>::rot_euler(b.body.body_roll, b.body.body_theta, 0.0f);
        const float relative_vel = 0.5f * (wheel_relative_velocity(left, b.body, body_to_level)
                                       + wheel_relative_velocity(right, b.body, body_to_level));
        // KF 估计髋部速度，加回轮轴相对髋部的运动，得到轮轴对地速度。
        next.lqr_state.dot_x = kalman_vel_observer_.get_kalman_data().kalman_vel + relative_vel;
        chassis_.update_data(next);
    }
}

std::pair<float,float> chassis_coor::leg_force_estimate()
{
    const auto reset = [&] {
        wheel_force_history_[0] = {};
        wheel_force_history_[1] = {};
        wheel_force_acc_filter_.clear();
        wheel_force_ = {};
        wheel_force_.left.external_force = wheel_force_.right.external_force = NAN;
        wheel_force_tick_ready_ = false;
    };
    if (!support_ready_ || !ins::ready()) {
        reset();
        return {NAN, NAN};
    }
    if (state_entry_) reset();
    const uint32_t now = bsp_time_get_ms();
    if (wheel_force_tick_ready_ && now == wheel_force_tick_)
        return {wheel_force_.left.external_force, wheel_force_.right.external_force};
    if (wheel_force_tick_ready_ && static_cast<uint32_t>(now - wheel_force_tick_) != 1u) reset();
    const auto& b = base_.get_data();
    // 只考虑 pitch 的水平投影；水平轴没有重力分量，a_h=a_b。
    const float acc_x = cosf(b.body.body_theta) * b.body.body_x_acc
                      + sinf(b.body.body_theta) * b.body.body_z_acc;
    if (!std::isfinite(acc_x)) {
        reset();
        return {NAN, NAN};
    }
    wheel_force_tick_ = now;
    wheel_force_tick_ready_ = true;
    wheel_force_.timestamp = now;
    wheel_force_.body_acc = wheel_force_acc_filter_.update(acc_x);
    const leg_data legs[2] = {left_leg_observer_->get_leg_data().first,
                              right_leg_observer_->get_leg_data().second};
    const motors wheels[2] = {b.motor_left, b.motor_right};
    const joints small[2] = {b.j4, b.j1}, big[2] = {b.j3, b.j2};
    wheel_force_side *sides[2] = {&wheel_force_.left, &wheel_force_.right};
    const auto fresh = [now](uint32_t stamp) {
        return stamp != 0 && static_cast<uint32_t>(now - stamp) <= WHEEL_FORCE_FEEDBACK_TIMEOUT_MS;
    };
    const auto leg_cog = [](float leg_len) {
        const auto& table = chassis_config::wheel_force_cog_table;
        const float length = std::clamp(leg_len, table.front().leg_len, table.back().leg_len);
        const auto upper = std::lower_bound(table.begin() + 1, table.end(), length,
            [](const auto& sample, float value) { return sample.leg_len < value; });
        const auto& lower = *(upper - 1);
        const float ratio = (length - lower.leg_len) / (upper->leg_len - lower.leg_len);
        return std::pair{std::lerp(lower.along, upper->along, ratio),
                         std::lerp(lower.offset, upper->offset, ratio)};
    };
    for (int i = 0; i < 2; ++i) {
        auto& h = wheel_force_history_[i];
        auto& out = *sides[i];
        const auto& d = support_data_[i];
        out = {};
        out.external_force = NAN;
        const float omega = wheels[i].angular_velocity + wheel_mount_rate(legs[i], big[i])
                          + b.body.body_gyro_pitch;
        if (!fresh(wheels[i].timestamp) || !fresh(small[i].timestamp) || !fresh(big[i].timestamp)
            || !std::isfinite(omega) || !std::isfinite(wheels[i].torque)
            || !std::isfinite(d.leg_len) || d.leg_len <= 0.0f
            || !std::isfinite(d.leg_theta) || !std::isfinite(d.leg_theta_dot)
            || !std::isfinite(d.leg_theta_dot2)) {
            h = {};
            continue;
        }
        out.wheel_omega = omega;
        out.wheel_torque = h.torque_filter.update(wheels[i].torque);
        if (!h.sampled) {
            h.last_omega = omega;
            h.sampled = true;
            continue;
        }
        constexpr float dt = 1.0f / 1000.0f;
        out.wheel_alpha = h.alpha_filter.update((omega - h.last_omega) / dt);
        h.last_omega = omega;
        const float s = sinf(d.leg_theta), c = cosf(d.leg_theta);
        const auto [along, offset] = leg_cog(d.leg_len);
        const float a = along * c + offset * s;
        const float centripetal = along * s - offset * c;
        out.leg_com_acc = wheel_force_.body_acc - a * d.leg_theta_dot2
                       + centripetal * d.leg_theta_dot * d.leg_theta_dot;
        out.leg_force = WHEEL_FORCE_LEG_MASS * out.leg_com_acc
                      + 0.5f * WHEEL_FORCE_BODY_MASS * wheel_force_.body_acc;
        out.traction_force = (out.wheel_torque - WHEEL_FORCE_INERTIA * out.wheel_alpha) / WHEEL_RADIUS;
        out.wheel_acc = WHEEL_RADIUS * out.wheel_alpha;
        out.external_force = out.traction_force - out.leg_force - WHEEL_MASS * out.wheel_acc;
        out.valid = std::isfinite(out.external_force);
        if (!out.valid) out.external_force = NAN;
    }
    return {wheel_force_.left.external_force, wheel_force_.right.external_force};
}

void chassis_coor::support_observer()
{
    const auto& b = base_.get_data().body;
    const auto& c = chassis_.get_data();
    const leg_state legs[2] = {c.left_leg_state, c.right_leg_state};
    const float acc_z = -sinf(b.body_theta) * b.body_x_acc
                      + cosf(b.body_theta) * b.body_z_acc - SUPPORT_GRAVITY;
    constexpr float dt = 1.0f / 1000.0f;
    for (int i = 0; i < 2; ++i) {
        auto& d = support_data_[i];
        const float theta_dot = legs[i].current_omega + b.body_gyro_pitch;
        d.leg_len_dot2 = support_ready_ ? support_len_acc_[i].update((legs[i].current_speed - d.leg_len_dot) / dt) : 0.0f;
        d.leg_theta_dot2 = support_ready_ ? support_theta_acc_[i].update((theta_dot - d.leg_theta_dot) / dt) : 0.0f;
        d.acc_z = acc_z;
        d.leg_len = legs[i].current_len;
        d.leg_len_dot = legs[i].current_speed;
        d.leg_theta = legs[i].current_rad - PI / 2.0f + b.body_theta;
        d.leg_theta_dot = theta_dot;
    }
    support_ready_ = true;
    wheel_support_force_ = wheel_support(support_data_[0], support_data_[1]);
}

std::pair<float,float> chassis_coor::wheel_support(support_clc_data left, support_clc_data right)
{
    const auto& b = base_.get_data();
    const auto calculate = [](const support_clc_data& d, std::pair<float,float> torque,
                              float small, float big) {
        const float j_phi = vmc_pol_clc(small, big, 1.0f, 0.0f).first;
        const float j_len = vmc_pol_clc(small, big, 0.0f, 1.0f).first;
        if (fabsf(j_len) < 1e-6f || d.leg_len <= 0.0f) return NAN;
        const float moment = torque.first + torque.second;
        const float force = (torque.first - j_phi * moment) / j_len;
        const float s = sinf(d.leg_theta), c = cosf(d.leg_theta);
        // 总关节扭矩已包含直角前馈，不再单独叠加 Y 推力。
        const float p = force * c - moment * s / d.leg_len;
        const float wheel_acc = d.acc_z - d.leg_len_dot2 * c
            + 2.0f * d.leg_len_dot * d.leg_theta_dot * s
            + d.leg_len * d.leg_theta_dot2 * s
            + d.leg_len * d.leg_theta_dot * d.leg_theta_dot * c;
        return p + WHEEL_MASS * (SUPPORT_GRAVITY + wheel_acc);
    };
    return {calculate(left, left_applied_torque_, b.j4.pos_, b.j3.pos_),
            calculate(right, right_applied_torque_, b.j1.pos_, b.j2.pos_)};
}

void chassis_coor::body_omega_clc()
{
    const auto& b = base_.get_data();
    const auto& c = chassis_.get_data();
    const auto& state = c.lqr_state;
    auto& slip = fsm_.slip_;

    const auto mount_rate = [](const joints& small, const joints& big) {
        float delta = fmodf(big.pos_ - small.pos_, 2.0f * PI);
        if (delta < 0.0f) delta += 2.0f * PI;
        const float half = 0.5f * delta;
        constexpr float k = LEG_LEN_AD / LEG_LEN_CD;
        const float s = k * sinf(half);
        // GW 方向为 joint_big − delta/2 − asin(k*sin(delta/2))。
        const float h = 1.0f + k * cosf(half) / sqrtf(1.0f - s * s);
        return big.vel_ - 0.5f * h * (big.vel_ - small.vel_);
    };
    const float left_wheel_vel = WHEEL_RADIUS * (b.motor_left.angular_velocity + mount_rate(b.j4, b.j3));
    const float right_wheel_vel = WHEEL_RADIUS * (b.motor_right.angular_velocity + mount_rate(b.j1, b.j2));
    slip.left_hip_vel = left_wheel_vel
        + c.left_leg_state.current_len * state.dot_left_theta * cosf(state.left_theta)
        + c.left_leg_state.current_speed * sinf(state.left_theta);
    slip.right_hip_vel = right_wheel_vel
        + c.right_leg_state.current_len * state.dot_right_theta * cosf(state.right_theta)
        + c.right_leg_state.current_speed * sinf(state.right_theta);
    slip.hip_gry = (slip.right_hip_vel - slip.left_hip_vel) / (2.0f * WHEEL_DIS);
    slip.ins_yaw_gry = b.body.body_gyro_yaw;
    // 正反转分别标定，零速补偿为零。
    slip.hip_gry += (slip.ins_yaw_gry >= 0.0f ? 0.04f : 0.02f) * slip.ins_yaw_gry;
}

void chassis_coor::slip_norm()
{
    auto& slip = fsm_.slip_;
    if (!driving_mode() ||
        static_cast<uint32_t>(bsp_time_get_ms() - normal_start_ms_) < SLIP_NORMAL_DELAY_MS) {
        slip.confidence = 0.0f;
        slip_quiet_ticks_ = 0;
        return;
    }
    if (fabsf(slip.hip_gry - slip.ins_yaw_gry) > SLIP_YAW_ERROR_THRESHOLD) {
        slip.confidence = std::min(1.0f, slip.confidence + SLIP_NORM_RISE_STEP);
        slip_quiet_ticks_ = 0;
    } else if (slip_quiet_ticks_ < SLIP_NORM_HOLD_TICKS) {
        ++slip_quiet_ticks_;
    } else {
        slip.confidence = std::max(0.0f, slip.confidence - SLIP_NORM_FALL_STEP);
    }
}

void chassis_coor::chassis_command()
{
    remote_ = rc::dr16::state();
    target_vel_ = 2.0f * std::clamp((float)remote_.rc_l[1] / 800.0f, -1.0f, 1.0f);
    target_omega_ = -5.0f * std::clamp((float)remote_.reserved / 660.0f, -1.0f, 1.0f);
    target_leg_vel_ = 0.3f * std::clamp((float)remote_.rc_r[1] / 800.0f, -1.0f, 1.0f);
    const bool start_enabled = remote_.s_l == 1 && remote_.s_r == -1;
    start_request_ = remote_seen_ && remote_.timestamp != 0 && start_enabled && !last_enabled_;
    step_request_ = remote_seen_ && remote_.timestamp != 0 && last_right_switch_ == -1 && remote_.s_r == 0;
    if (remote_.timestamp != 0) {
        remote_seen_ = true;
        last_enabled_ = start_enabled;
        last_right_switch_ = remote_.s_r;
    }
}

void chassis_coor::off_ground_check()
{
    if (!driving_mode() ||
        static_cast<uint32_t>(bsp_time_get_ms() - normal_start_ms_) < OFF_GROUND_NORMAL_DELAY_MS) {
        fsm_.off_ground_flag = false;
        off_ground_ticks_[0] = off_ground_ticks_[1] = on_ground_ticks_ = 0;
        return;
    }
    const float force[2] = {wheel_support_force_.first, wheel_support_force_.second};
    if (!fsm_.off_ground_flag) {
        for (int i = 0; i < 2; ++i) {
            if (std::isfinite(force[i]) && force[i] < OFF_GROUND_FORCE_THRESHOLD)
                ++off_ground_ticks_[i];
            else off_ground_ticks_[i] = 0;
        }
        if (off_ground_ticks_[0] >= GROUND_CONFIRM_TICKS || off_ground_ticks_[1] >= GROUND_CONFIRM_TICKS) {
            fsm_.off_ground_flag = true;
            off_ground_ticks_[0] = off_ground_ticks_[1] = on_ground_ticks_ = 0;
        }
    } else {
        if (std::isfinite(force[0]) && std::isfinite(force[1]) &&
            force[0] > ON_GROUND_FORCE_THRESHOLD && force[1] > ON_GROUND_FORCE_THRESHOLD)
            ++on_ground_ticks_;
        else on_ground_ticks_ = 0;
        if (on_ground_ticks_ >= GROUND_CONFIRM_TICKS) {
            fsm_.off_ground_flag = false;
            on_ground_ticks_ = 0;
        }
    }
}

void chassis_coor::chassis_condition()
{
    const auto& b = base_.get_data();
    const auto& c = chassis_.get_data();
    const float left_angle = wrap_angle(c.left_leg_state.current_rad - STAND_LEG_RAD);
    const float right_angle = wrap_angle(c.right_leg_state.current_rad - STAND_LEG_RAD);
    const bool motors_safe = b.j1.state == 1 && b.j2.state == 1 && b.j3.state == 1 && b.j4.state == 1;
    const bool leg_angles_safe = step_recovering()
        ? std::isfinite(left_angle) && std::isfinite(right_angle)
        : fabsf(left_angle) <= BODY_LEG_DEG_SAFE && fabsf(right_angle) <= BODY_LEG_DEG_SAFE;
    const bool posture_safe = leg_angles_safe && fabsf(b.body.body_theta) <= BODY_PITCH_SAFE;
    auto next = fsm_.ctrl;
    switch (fsm_.ctrl) {
        case E_REST:
            if (start_request_ && motors_safe) next = E_STAND;
            break;
        case E_STAND:
        case E_NORMAL:
        case E_STEP:
            // LQR 接管后延迟启用倾角保护，电机状态始终检查。
            if (!motors_safe || (driving_mode() &&
                static_cast<uint32_t>(bsp_time_get_ms() - normal_start_ms_) >= LQR_ANGLE_GUARD_DELAY_MS &&
                !posture_safe)) {
                next = E_ERROR;
            } else if (remote_.s_l != 1 || remote_.s_r == 1 ||
                       (fsm_.ctrl == E_STAND && !step_getup_ && remote_.s_r != -1)) {
                next = E_REST;
            } else if (fsm_.ctrl == E_STAND) {
                const bool ready =
                    c.left_leg_state.current_len >= STAND_LEN_MIN - 0.4 && c.left_leg_state.current_len <= STAND_LEN_MAX &&
                    c.right_leg_state.current_len >= STAND_LEN_MIN - 0.4 && c.right_leg_state.current_len <= STAND_LEN_MAX &&
                    fabsf(left_angle) <= STAND_LEG_RAD_TOL && fabsf(right_angle) <= STAND_LEG_RAD_TOL;
                if (ready) next = E_NORMAL;
            } else if (fsm_.ctrl == E_NORMAL && step_request_) {
                next = E_STEP;
            } else if (fsm_.ctrl == E_STEP && step_phase_ == step_phase::retract &&
                       c.left_leg_state.current_len < STEP_GETUP_LEN &&
                       c.right_leg_state.current_len < STEP_GETUP_LEN) {
                next = E_STAND;
            } else if (fsm_.ctrl == E_STEP && remote_.s_r == -1) {
                next = step_recovering() ? E_REST : E_NORMAL;
            }
            break;
        case E_JUMP:
            if (remote_.s_l != 1) next = E_REST;
            break;
        case E_ERROR:
            break;
    }
    if (next != fsm_.ctrl) {
        if (fsm_.ctrl == E_STAND && next == E_NORMAL)
            normal_start_ms_ = bsp_time_get_ms();
        state_entry_ = !(fsm_.ctrl == E_STEP && next == E_NORMAL);
        step_getup_ = fsm_.ctrl == E_STEP && next == E_STAND;
        fsm_.ctrl = next;
        step_phase_ = step_phase::approach;
        restart_pending_ = next == E_ERROR;
    }
    off_ground_check();
}

void chassis_coor::chassis_scheduler()
{
    const auto& b = base_.get_data();
    const auto& c = chassis_.get_data();
    lqr_state_ = c.lqr_state;
    left_cmd_ = {};
    right_cmd_ = {};
    output_ = {};
    if (!driving_mode()) target_vel_ = target_omega_ = 0.0f;
    if (fsm_.ctrl != E_NORMAL) target_leg_vel_ = 0.0f;

    left_cmd_.current_len = c.left_leg_state.current_len;
    left_cmd_.current_speed = c.left_leg_state.current_speed;
    left_cmd_.current_rad = c.left_leg_state.current_rad;
    left_cmd_.current_omega = c.left_leg_state.current_omega;
    left_cmd_.small_rad = b.j4.pos_;
    left_cmd_.big_rad = b.j3.pos_;
    right_cmd_.current_len = c.right_leg_state.current_len;
    right_cmd_.current_speed = c.right_leg_state.current_speed;
    right_cmd_.current_rad = c.right_leg_state.current_rad;
    right_cmd_.current_omega = c.right_leg_state.current_omega;
    right_cmd_.small_rad = b.j1.pos_;
    right_cmd_.big_rad = b.j2.pos_;

    switch (fsm_.ctrl) {
        case E_STAND: getup(); break;
        case E_NORMAL: base_chassis_ctrl(); break;
        case E_STEP: step_up(); break;
        case E_JUMP: jump(); break;
        case E_REST:
        case E_ERROR: rest(); break;
    }
    state_entry_ = false;
}

void chassis_coor::getup()
{
    left_cmd_.target_len = right_cmd_.target_len = STAND_LEG_LEN;
    left_cmd_.rad_error = wrap_angle(STAND_LEG_RAD - left_cmd_.current_rad);
    right_cmd_.rad_error = wrap_angle(STAND_LEG_RAD - right_cmd_.current_rad);
}

void chassis_coor::base_chassis_ctrl()
{
    if (state_entry_) {
        target_height_ = NORMAL_INIT_HEIGHT;
        left_leg_ctrl_->leg_clear();
        right_leg_ctrl_->leg_clear();
        if (lqr_ctrl_) lqr_ctrl_->lqr_set_zero(lqr_state_);
    } else {
        constexpr float dt = 1.0f / WHEEL_CHASSIS_HZ;
        target_height_ = std::clamp(target_height_ + target_leg_vel_ * dt, STAND_LEG_LEN, NORMAL_HEIGHT_MAX);
    }
    left_cmd_.target_len = fabsf(lqr_state_.left_theta) < NORMAL_HEIGHT_COMP_ANGLE ?
                           target_height_ / cosf(lqr_state_.left_theta) : target_height_;
    right_cmd_.target_len = fabsf(lqr_state_.right_theta) < NORMAL_HEIGHT_COMP_ANGLE ?
                            target_height_ / cosf(lqr_state_.right_theta) : target_height_;
    if (fsm_.off_ground_flag) {
        left_cmd_.target_len = right_cmd_.target_len = target_height_;
        const float target_rad = STAND_LEG_RAD - lqr_state_.theta;
        left_cmd_.rad_error = wrap_angle(target_rad - left_cmd_.current_rad);
        right_cmd_.rad_error = wrap_angle(target_rad - right_cmd_.current_rad);
    }
    left_cmd_.target_len = std::clamp(left_cmd_.target_len, LEG_LEN_MIN, LEG_LEN_MAX);
    right_cmd_.target_len = std::clamp(right_cmd_.target_len, LEG_LEN_MIN, LEG_LEN_MAX);
}

void chassis_coor::rest()
{
    if (!state_entry_) return;
    left_leg_ctrl_->leg_disable();
    right_leg_ctrl_->leg_disable();
    if (lqr_ctrl_) lqr_ctrl_->lqr_disable();
    base_data_observer_->reset_wheel_odometry();
    leg_motion_distance_ = 0.0f;
    leg_motion_ready_ = false;
    support_ready_ = false;
    for (int i = 0; i < 2; ++i) {
        support_data_[i] = {};
        support_len_acc_[i].clear();
        support_theta_acc_[i].clear();
    }
    wheel_support_force_ = {};
    left_leg_observer_->leg_clear();
    if (right_leg_observer_ != left_leg_observer_) right_leg_observer_->leg_clear();
    target_height_ = NORMAL_INIT_HEIGHT;
}

void chassis_coor::jump() {}

void chassis_coor::step_up()
{
    leg_force_estimate();
    if (step_phase_ == step_phase::approach && step_collision_detected())
        step_phase_ = step_phase::swing_back;

    const bool recovering = step_recovering();
    if (recovering || fsm_.off_ground_flag) {
        const float target_rad = recovering ? STEP_REAR_ANGLE : STAND_LEG_RAD - lqr_state_.theta;
        left_cmd_.rad_error = wrap_angle(target_rad - left_cmd_.current_rad);
        right_cmd_.rad_error = wrap_angle(target_rad - right_cmd_.current_rad);
    }
    if (step_phase_ == step_phase::swing_back &&
        fabsf(left_cmd_.rad_error) <= STEP_REAR_ANGLE_TOL &&
        fabsf(right_cmd_.rad_error) <= STEP_REAR_ANGLE_TOL)
        step_phase_ = step_phase::retract;
    left_cmd_.target_len = right_cmd_.target_len =
        step_phase_ == step_phase::retract ? STEP_RETRACT_LEG_LEN : STEP_LEG_LEN;
}

bool chassis_coor::step_collision_detected() const
{
    const auto& left = wheel_force_.left;
    const auto& right = wheel_force_.right;
    return (left.valid && left.external_force > STEP_RESISTANCE_THRESHOLD)
        || (right.valid && right.external_force > STEP_RESISTANCE_THRESHOLD);
}

void chassis_coor::restart()
{
    motor::dm *joints[] = {motors_.right_forward, motors_.right_back, motors_.left_back, motors_.left_forward};
    for (auto *joint : joints) {
        if (joint->state().err == 1) continue;
        joint->reset();
        joint->enable();
    }
    motor::dji *wheels[] = {motors_.left, motors_.right};
    for (auto *wheel : wheels) {
        if (wheel->enabled) continue;
        wheel->clear();
        wheel->enable();
    }
}

void chassis_coor::chassis_controller()
{
    output_ = {};
    const bool driving = driving_mode();
    if (!driving && fsm_.ctrl != E_STAND) {
        left_leg_ctrl_->leg_disable();
        right_leg_ctrl_->leg_disable();
        if (lqr_ctrl_) lqr_ctrl_->lqr_disable();
        return;
    }
    left_leg_ctrl_->leg_enable();
    right_leg_ctrl_->leg_enable();
    if (driving) {
        if (lqr_ctrl_ && !fsm_.off_ground_flag && !step_recovering()) {
            lqr_ctrl_->lqr_enable(lqr_state_);
            lqr_ctrl_->lqr_clc_fitted(target_vel_, target_omega_, lqr_state_,
                                     left_cmd_.current_len, right_cmd_.current_len);
            output_.lqr = lqr_ctrl_->get_output();
        } else if (lqr_ctrl_) {
            lqr_ctrl_->lqr_disable();
        }
        constexpr float support_force_y = CAR_WEIGHT / 4.0f * 9.8f;
        left_cmd_.forward_force_L = support_force_y * support_scale(lqr_state_.left_theta) * sinf(left_cmd_.current_rad);
        right_cmd_.forward_force_L = support_force_y * support_scale(lqr_state_.right_theta) * sinf(right_cmd_.current_rad);
    } else if (lqr_ctrl_) {
        lqr_ctrl_->lqr_disable();
    }
    const bool control_leg_angle = !driving || fsm_.off_ground_flag || step_recovering();
    left_leg_ctrl_->leg_ctrl_clc(left_cmd_, true, control_leg_angle);
    right_leg_ctrl_->leg_ctrl_clc(right_cmd_, true, control_leg_angle);
    output_.left_leg = left_leg_ctrl_->get_output();
    output_.right_leg = right_leg_ctrl_->get_output();
}

void chassis_coor::chassis_actuator()
{
    const bool driving = driving_mode();
    const bool lqr_active = driving && !fsm_.off_ground_flag && !step_recovering();
    const bool active = driving || fsm_.ctrl == E_STAND;
    float j1 = 0, j2 = 0, j3 = 0, j4 = 0;
    if (active) {
        j1 = output_.right_leg.len_ctrl_small + output_.right_leg.rad_ctrl_small
            + output_.right_leg.forward_cod_small + output_.right_leg.forward_poly_small;
        j2 = output_.right_leg.len_ctrl_big + output_.right_leg.rad_ctrl_big
            + output_.right_leg.forward_cod_big + output_.right_leg.forward_poly_big;
        j3 = output_.left_leg.len_ctrl_big + output_.left_leg.rad_ctrl_big
            + output_.left_leg.forward_cod_big + output_.left_leg.forward_poly_big;
        j4 = output_.left_leg.len_ctrl_small + output_.left_leg.rad_ctrl_small
            + output_.left_leg.forward_cod_small + output_.left_leg.forward_poly_small;
        if (lqr_active && lqr_ctrl_) {
            const auto [left_small, left_big] = vmc_pol_clc(
                left_cmd_.small_rad, left_cmd_.big_rad, output_.lqr.T_b_l, 0.0f);
            const auto [right_small, right_big] = vmc_pol_clc(
                right_cmd_.small_rad, right_cmd_.big_rad, output_.lqr.T_b_r, 0.0f);
            j1 += right_small;
            j2 += right_big;
            j3 += left_big;
            j4 += left_small;
        }
    }
    const auto send_joint = [](motor::dm *joint, float torque, float dir) {
        const float limit = std::min(JOINT_TORQUE_LIMIT, joint->get_param()->t_max);
        const float sent = std::clamp(torque * dir, -limit, limit);
        joint->control(0, 0, 0, 0, sent);
        return sent * dir;
    };
    right_applied_torque_.first = send_joint(motors_.right_forward, j1, J1_dir);
    right_applied_torque_.second = send_joint(motors_.right_back, j2, J2_dir);
    left_applied_torque_.second = send_joint(motors_.left_back, j3, J3_dir);
    left_applied_torque_.first = send_joint(motors_.left_forward, j4, J4_dir);
    // 轮轴力矩 N·m 转原始电流指令。
    constexpr float rotor_kt = WHEEL_ORIGINAL_TORQUE_CONSTANT / WHEEL_ORIGINAL_REDUCTION;
    constexpr float torque_to_current = WHEEL_MAX_RAW_CURRENT / (WHEEL_MAX_CURRENT * rotor_kt * WHEEL_REDUCTION);
    motors_.left->update(lqr_active ? output_.lqr.T_w_l * LEFT_MOTOR_DIR * torque_to_current : 0.0f);
    motors_.right->update(lqr_active ? output_.lqr.T_w_r * RIGHT_MOTOR_DIR * torque_to_current : 0.0f);
    if (restart_pending_) {
        restart();
        restart_pending_ = false;
    }

    if (lqr_ctrl_) {
        const bool step_mode = fsm_.ctrl == E_STEP;
        bsp_uart_printf(E_UART_1, "%f,%f,%f,%f\r\n",
                        right_cmd_.target_len, right_cmd_.current_len,
                        step_mode ? wheel_force_.left.external_force : NAN,
                        step_mode ? wheel_force_.right.external_force : NAN);
    }
}
