//
// Created by KLnormal on 2026/11/9.
//

#include "chassis_coor.h"
#include "chassis_data_conifg.h"
#include "alg/firc_feed.h"
#include "alg/gas_spring.h"
#include "bsp/time.h"
#include "bsp/uart.h"
#include <algorithm>
#include <cmath>
#include <cstring>

using namespace Coordinator;

namespace {
constexpr firc_feed::params joint_friction{
    .static_torque = 0.55f,
    .static_activation = 0.10f,
    .coulomb = 0.40864f,
    .viscous = 0.011405f,
    .dynamic_ratio = 0.95f,
    .dynamic_activation = 0.10f,
    .omega_low = 0.05f,
    .omega_high = 0.35f,
    .max_speed = 10.89f,
};

float wheel_friction_compensation(const Observer::motors& wheel, uint32_t now,
                                  const chassis_config::wheel_friction_curve& curve)
{
    const float omega = wheel.angular_velocity;
    if (!std::isfinite(omega) || wheel.timestamp == 0 ||
        now - wheel.timestamp > WHEEL_FORCE_FEEDBACK_TIMEOUT_MS) return 0.0f;

    // 仅限制阻力曲线的取值范围，激活函数使用带方向的实测轮速。
    const float speed = std::clamp(std::abs(omega), curve.min_speed, chassis_config::wheel_friction_max_speed);
    const float delta = speed - curve.min_speed;
    float torque = curve.coeff.back();
    for (auto i = curve.coeff.size() - 1; i > 0; --i)
        torque = torque * delta + curve.coeff[i - 1];
    return std::tanh(omega / chassis_config::wheel_friction_a) * torque;
}

// 腿摆角相对机体竖直，rad。重力前馈在两个边界处斜率均为零。
float gravity_gain(float leg_rad)
{
    static_assert(LEG_GRAVITY_FULL_ANGLE < LEG_GRAVITY_ZERO_ANGLE);
    const float angle = fabsf(leg_rad - PI / 2.0f);
    const float u = std::clamp((LEG_GRAVITY_ZERO_ANGLE - angle) /
                               (LEG_GRAVITY_ZERO_ANGLE - LEG_GRAVITY_FULL_ANGLE), 0.0f, 1.0f);
    return u * u * (3.0f - 2.0f * u);
}

float jump_wheel_current(const Observer::motors& wheel, uint32_t now)
{
    if (wheel.timestamp == 0 || now - wheel.timestamp > WHEEL_FORCE_FEEDBACK_TIMEOUT_MS ||
        !std::isfinite(wheel.angular_velocity)) return 0.0f;
    const float rotor_speed = wheel.angular_velocity * WHEEL_REDUCTION;
    const float current = std::clamp(-JUMP_ROTOR_SPEED_KP * rotor_speed,
                                     -JUMP_WHEEL_CURRENT_LIMIT, JUMP_WHEEL_CURRENT_LIMIT);
    return current * (WHEEL_MAX_RAW_CURRENT / WHEEL_MAX_CURRENT);
}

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
                              const float (&level_x)[3])
{
    const float cos_phi = std::cos(leg.leg_phi), sin_phi = std::sin(leg.leg_phi);
    const float x = leg.leg_len * cos_phi, z = -leg.leg_len * sin_phi;
    const float tangent_speed = leg.leg_len * leg.leg_phi_dot;

    // 机体 X 向前、Z 向上。左右安装点的横向偏置在轮轴中心平均时相消。
    const float vx = leg.leg_len_dot * cos_phi - tangent_speed * sin_phi + posture.body_gyro_pitch * z;
    const float vy = posture.body_gyro_yaw * x - posture.body_gyro_roll * z;
    const float vz = -leg.leg_len_dot * sin_phi - tangent_speed * cos_phi - posture.body_gyro_pitch * x;
    return level_x[0] * vx + level_x[1] * vy + level_x[2] * vz;
}

std::pair<float,float> body_velocity_clc(const chassis_basedata& chassis, const leg_data& left_leg, const leg_data& right_leg)
{
    const auto& posture = chassis.body;
    // Ry(pitch) * Rx(roll) 的第一行，投影到机头的水平前向。
    const float sin_pitch = sinf(posture.body_theta);
    const float level_x[3] = {cosf(posture.body_theta), sin_pitch * sinf(posture.body_roll),
                             sin_pitch * cosf(posture.body_roll)};

    const float left_mount_rate = wheel_mount_rate(left_leg, chassis.j3);
    const float right_mount_rate = wheel_mount_rate(right_leg, chassis.j2);
    const float body_axle_rate = posture.body_gyro_pitch;
    const float vel_wheel_left = WHEEL_RADIUS * (chassis.motor_left.angular_velocity + left_mount_rate + body_axle_rate);
    const float vel_wheel_right = WHEEL_RADIUS * (chassis.motor_right.angular_velocity + right_mount_rate + body_axle_rate);
    const float vel_wheel = 0.5f * (vel_wheel_left + vel_wheel_right);
    const float relative_left = wheel_relative_velocity(left_leg, posture, level_x);
    const float relative_right = wheel_relative_velocity(right_leg, posture, level_x);
    const float relative_vel = 0.5f * (relative_left + relative_right);
    return {vel_wheel - relative_vel, relative_vel};
}

float wrap_angle(float angle) {
    return atan2f(sinf(angle), cosf(angle));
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
    const auto [left, paired_right] = left_leg_observer_->get_leg_data();
    const auto right = right_leg_observer_ == left_leg_observer_ ? paired_right
                                                                : right_leg_observer_->get_leg_data().second;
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
    next.step_height_diff = roll_feed(left.leg_pos_y, right.leg_pos_y);
    const bool motion_active = command_.mode == E_STAND || driving_mode();
    float relative_vel = 0.0f;
    if (motion_active) {
        const auto [body_vel, relative] = body_velocity_clc(b, left, right);
        next.lqr_state.dot_x = body_vel;
        relative_vel = relative;
        const float encoder_velocity = 0.5f * (b.motor_left.linear_velocity + b.motor_right.linear_velocity);
        // 与速度使用同一补偿：S_body = S_encoder − ∫(v_encoder − v_body)dt。
        if (leg_motion_ready_)
            leg_motion_distance_ += (encoder_velocity - next.lqr_state.dot_x) * (1.0f / 1000.0f);
        leg_motion_ready_ = true;
    }
    next.lqr_state.x -= leg_motion_distance_;
    body_omega_clc(next);
    support_observer(next);
    slip_norm();
    const auto& slip = fsm_.slip_;
    const float q_vv = slip.active ? SLIP_KF_Q_VEL : CHASSIS_KF_Q_VEL;
    const float q_aa = slip.active ? SLIP_KF_Q_ACC : CHASSIS_KF_Q_ACC;
    const float r_vv = slip.active ? SLIP_KF_R_VEL : CHASSIS_KF_R_VEL;
    const float r_aa = slip.active ? SLIP_KF_R_ACC : CHASSIS_KF_R_ACC;
    kalman_vel_observer_.kalman_clc(b.body.body_x_acc,
        slip.left_hip_vel, slip.right_hip_vel, q_vv, q_aa, r_vv, r_aa);
    if (slip.active && motion_active) {
        // KF 估计髋部速度，加回轮轴相对髋部的运动，得到轮轴对地速度。
        next.lqr_state.dot_x = kalman_vel_observer_.get_kalman_data().kalman_vel + relative_vel;
    }
    chassis_.update_data(next);
}

float chassis_coor::roll_feed(float left_y, float right_y)
{
    const float roll = base_.get_data().body.body_roll;
    // leg_pos_y = leg_len * cos(theta)，沿机体竖直向下为正。
    return (right_y - left_y) * cosf(roll) + (2.0f * WHEEL_DIS) * sinf(roll);
}

void chassis_coor::leg_force_estimate()
{
    const auto reset = [&] {
        wheel_force_history_[0] = {};
        wheel_force_history_[1] = {};
        wheel_force_acc_filter_.clear();
        wheel_external_force_[0] = wheel_external_force_[1] = NAN;
        wheel_force_tick_ready_ = false;
    };
    if (!support_ready_ || !ins::ready()) {
        reset();
        return;
    }
    if (state_entry_) reset();
    const uint32_t now = bsp_time_get_ms();
    if (wheel_force_tick_ready_ && now == wheel_force_tick_) return;
    if (wheel_force_tick_ready_ && static_cast<uint32_t>(now - wheel_force_tick_) != 1u) reset();
    const auto& b = base_.get_data();
    // 只考虑 pitch 的水平投影；水平轴没有重力分量，a_h=a_b。
    const float acc_x = cosf(b.body.body_theta) * b.body.body_x_acc
                      + sinf(b.body.body_theta) * b.body.body_z_acc;
    if (!std::isfinite(acc_x)) {
        reset();
        return;
    }
    wheel_force_tick_ = now;
    wheel_force_tick_ready_ = true;
    const float body_acc = wheel_force_acc_filter_.update(acc_x);
    const leg_data legs[2] = {left_leg_observer_->get_leg_data().first,
                              right_leg_observer_->get_leg_data().second};
    const motors *wheels[2] = {&b.motor_left, &b.motor_right};
    const joints *small[2] = {&b.j4, &b.j1}, *big[2] = {&b.j3, &b.j2};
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
        const auto& d = support_data_[i];
        const auto& wheel = *wheels[i];
        auto& external_force = wheel_external_force_[i];
        external_force = NAN;
        const float omega = wheel.angular_velocity + wheel_mount_rate(legs[i], *big[i])
                          + b.body.body_gyro_pitch;
        if (!fresh(wheel.timestamp) || !fresh(small[i]->timestamp) || !fresh(big[i]->timestamp)
            || !std::isfinite(omega) || !std::isfinite(wheel.torque)
            || !std::isfinite(d.leg_len) || d.leg_len <= 0.0f
            || !std::isfinite(d.leg_theta) || !std::isfinite(d.leg_theta_dot)
            || !std::isfinite(d.leg_theta_dot2)) {
            h = {};
            continue;
        }
        const float wheel_torque = h.torque_filter.update(wheel.torque);
        if (!h.sampled) {
            h.last_omega = omega;
            h.sampled = true;
            continue;
        }
        constexpr float dt = 1.0f / 1000.0f;
        const float wheel_alpha = h.alpha_filter.update((omega - h.last_omega) / dt);
        h.last_omega = omega;
        const float s = sinf(d.leg_theta), c = cosf(d.leg_theta);
        const auto [along, offset] = leg_cog(d.leg_len);
        const float a = along * c + offset * s;
        const float centripetal = along * s - offset * c;
        const float leg_com_acc = body_acc - a * d.leg_theta_dot2
                                + centripetal * d.leg_theta_dot * d.leg_theta_dot;
        const float leg_force = WHEEL_FORCE_LEG_MASS * leg_com_acc
                              + 0.5f * WHEEL_FORCE_BODY_MASS * body_acc;
        const float traction_force = (wheel_torque - WHEEL_FORCE_INERTIA * wheel_alpha) / WHEEL_RADIUS;
        const float wheel_acc = WHEEL_RADIUS * wheel_alpha;
        const float force = traction_force - leg_force - WHEEL_MASS * wheel_acc;
        if (std::isfinite(force)) external_force = force;
    }
}

void chassis_coor::support_observer(const processed_data& c)
{
    const auto& b = base_.get_data().body;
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
    // 由实测腿长反求膝内角。支撑力估算取竖直分量，控制前馈抵消完整轴向力。
    const auto spring_force = [](gas_spring::side leg, float len) {
        constexpr float a = LEG_LEN_AG, b = LEG_LEN_GW;
        const float cos_knee = (a * a + b * b - len * len) / (2.0f * a * b);
        const float beta = acosf(std::clamp(cos_knee, -1.0f, 1.0f));
        return gas_spring::force(leg, beta);
    };
    spring_force_ = {spring_force(gas_spring::side::left, support_data_[0].leg_len),
                     spring_force(gas_spring::side::right, support_data_[1].leg_len)};
    wheel_support_force_ = wheel_support(support_data_[0], support_data_[1]);
}

std::pair<float,float> chassis_coor::wheel_support(const support_clc_data& left, const support_clc_data& right)
{
    const auto& b = base_.get_data();
    const auto calculate = [](const support_clc_data& d, std::pair<float,float> torque,
                              float small, float big, float spring_force) {
        if (d.leg_len <= 0.0f) return NAN;
        const auto [moment, motor_force] = vmc_pol_inverse(small, big, torque.first, torque.second);
        // 电机力包含已下发的补偿项。叠加弹簧模型推力（伸腿为正，N）后再投影到竖直方向。
        const float leg_force = motor_force + spring_force;
        const float s = sinf(d.leg_theta), c = cosf(d.leg_theta);
        const float vertical_force = leg_force * c - moment * s / d.leg_len;
        const float wheel_acc = d.acc_z - d.leg_len_dot2 * c
            + 2.0f * d.leg_len_dot * d.leg_theta_dot * s
            + d.leg_len * d.leg_theta_dot2 * s
            + d.leg_len * d.leg_theta_dot * d.leg_theta_dot * c;
        return vertical_force + WHEEL_MASS * (SUPPORT_GRAVITY + wheel_acc);
    };
    return {calculate(left, left_applied_torque_, b.j4.pos_, b.j3.pos_, spring_force_.first),
            calculate(right, right_applied_torque_, b.j1.pos_, b.j2.pos_, spring_force_.second)};
}

void chassis_coor::body_omega_clc(const processed_data& c)
{
    const auto& b = base_.get_data();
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
    if (!driving_mode() || jump_mode(command_.mode) ||
        static_cast<uint32_t>(bsp_time_get_ms() - normal_start_ms_) < SLIP_NORMAL_DELAY_MS) {
        slip.confidence = 0.0f;
        slip.quiet_ticks = 0;
        slip.active = false;
        return;
    }
    if (fabsf(slip.hip_gry - slip.ins_yaw_gry) > SLIP_YAW_ERROR_THRESHOLD) {
        slip.confidence = std::min(1.0f, slip.confidence + SLIP_NORM_RISE_STEP);
        slip.quiet_ticks = 0;
    } else if (slip.quiet_ticks < SLIP_NORM_HOLD_TICKS) {
        ++slip.quiet_ticks;
    } else {
        slip.confidence = std::max(0.0f, slip.confidence - SLIP_NORM_FALL_STEP);
    }
    if (slip.confidence >= SLIP_KF_CONFIDENCE_ENTER) slip.active = true;
    else if (slip.confidence <= SLIP_KF_CONFIDENCE_EXIT) slip.active = false;
}

bool chassis_coor::jump_length_window::update(uint32_t now, float left, float right)
{
    if (!std::isfinite(left) || !std::isfinite(right)) {
        reset();
        return false;
    }
    // 1 kHz 下含首尾共 101 个采样点，缺拍后重新累计。
    if (count && now == last_ms) return false;
    if (count && now - last_ms != 1u) reset();
    last_ms = now;
    lengths[index] = {left, right};
    index = (index + 1) % lengths.size();
    if (count < lengths.size()) ++count;
    if (count < lengths.size()) return false;

    sample low{left, right}, high{left, right};
    for (const auto& value : lengths) {
        low.left = std::min(low.left, value.left);
        low.right = std::min(low.right, value.right);
        high.left = std::max(high.left, value.left);
        high.right = std::max(high.right, value.right);
    }
    return high.left <= low.left + JUMP_STABLE_LEN_RANGE &&
           high.right <= low.right + JUMP_STABLE_LEN_RANGE;
}

void chassis_coor::chassis_command()
{
    const auto mode = command_.mode;
    const auto remote = rc::dr16::state();
    const auto now = bsp_time_get_ms();
    auto requested_mode = E_REST;
    bool start_request = false, step_request = false;
    if (remote.timestamp != 0) {
        if (remote.s_l == 0 && remote.s_r == -1) requested_mode = E_STAND;
        else if (remote.s_l == 0 && remote.s_r == 0) requested_mode = E_STEP;
        else if (remote.s_l == 1 && remote.s_r == -1) requested_mode = E_JUMP_READY;
        else if (remote.s_l == 1 && remote.s_r == 0 && jump_mode(mode)) requested_mode = E_JUMP;

        const bool start_selected = requested_mode == E_STAND;
        start_request = remote_seen_ && start_selected && !last_start_selected_;
        step_request = requested_mode == E_STEP && last_start_selected_;
        remote_seen_ = true;
        last_start_selected_ = start_selected;
    }
    // 双下档保持期间允许关节恢复后再复位，只回待机，起身仍需另一次切档。
    const bool remote_fresh = remote.timestamp != 0 && now - remote.timestamp < 100u;
    if (mode == E_ERROR && !(remote_fresh && remote.s_l == -1 && remote.s_r == -1)) return;
    const bool rest_selected = remote_fresh && requested_mode == E_REST;
    if (stop_phase_ == stop_phase::wait_rest) {
        if (rest_selected) stop_phase_ = stop_phase::idle;
        return;
    }

    const auto& b = base_.get_data();
    const auto& c = chassis_.get_data();
    const float left_angle = wrap_angle(c.left_leg_state.current_rad - STAND_LEG_RAD);
    const float right_angle = wrap_angle(c.right_leg_state.current_rad - STAND_LEG_RAD);
    const bool posture_valid = std::isfinite(left_angle) && std::isfinite(right_angle) &&
                               std::isfinite(b.body.body_theta);
    const bool motors_safe = b.j1.state == 1 && b.j2.state == 1 && b.j3.state == 1 && b.j4.state == 1;
    const bool jump_selected = jump_mode(requested_mode);
    const bool leg_angles_safe = step_recovering() && !jump_selected
        ? std::isfinite(left_angle) && std::isfinite(right_angle)
        : fabsf(left_angle) <= BODY_LEG_DEG_SAFE && fabsf(right_angle) <= BODY_LEG_DEG_SAFE;
    const bool posture_safe = leg_angles_safe && fabsf(b.body.body_theta) <= BODY_PITCH_SAFE;
    const bool posture_guard = jump_mode(mode) || (jump_selected && motors_safe) ||
        (driving_mode() && now - normal_start_ms_ >= LQR_ANGLE_GUARD_DELAY_MS);

    const auto fresh = [now](const Observer::joints& joint) {
        return joint.timestamp != 0 && now - joint.timestamp <= WHEEL_FORCE_FEEDBACK_TIMEOUT_MS;
    };
    const bool joints_fresh = fresh(b.j1) && fresh(b.j2) && fresh(b.j3) && fresh(b.j4);
    auto next = mode;
    if ((mode == E_NORMAL && rest_selected) || stopping()) {
        next = E_REST;
        // 主动停机从切档当帧起允许大摆角和大俯仰角，两段仍要求姿态和关节反馈有效。
        if (!motors_safe || !joints_fresh || !posture_valid) {
            next = E_ERROR;
        } else if (mode == E_NORMAL) {
            stop_start_ms_ = now;
            stop_phase_ = stop_phase::retract;
        } else {
            // 两段共用起点，跨毫秒计数回绕仍按实际经过时间切换。
            const uint32_t elapsed = now - stop_start_ms_;
            if (!remote_fresh || elapsed >= STOP_RETRACT_MS + STOP_SPRING_MS) {
                stop_phase_ = rest_selected ? stop_phase::idle : stop_phase::wait_rest;
                state_entry_ = true; // 此时才清理观测器和里程
            } else if (elapsed >= STOP_RETRACT_MS) {
                stop_phase_ = stop_phase::extend;
            }
        }
    } else if ((mode != E_REST && !motors_safe) || (posture_guard && !posture_safe)) {
        next = E_ERROR;
    } else {
        switch (mode) {
            case E_REST:
            case E_JUMP_READY:
            case E_JUMP:
                if (motors_safe)
                    next = start_request ? E_STAND : (jump_selected ? requested_mode : E_REST);
                break;
            case E_STAND:
            case E_NORMAL:
            case E_STEP:
                if (jump_selected) {
                    next = requested_mode;
                } else if (requested_mode != E_STAND &&
                           (requested_mode != E_STEP || (mode == E_STAND && !step_getup_))) {
                    next = E_REST;
                } else if (mode == E_STAND) {
                    const bool left_ready = fabsf(left_angle) <= STAND_LEG_RAD_TOL;
                    const bool right_ready = fabsf(right_angle) <= STAND_LEG_RAD_TOL;
                    if (!stand_right_started_) {
                        stand_right_started_ = left_ready;
                    } else if (left_ready && right_ready) {
                        next = E_NORMAL;
                    }
                } else if (mode == E_NORMAL && step_request) {
                    next = E_STEP;
                } else if (mode == E_STEP && step_phase_ == step_phase::retract &&
                           c.left_leg_state.current_len < STEP_GETUP_LEN &&
                           c.right_leg_state.current_len < STEP_GETUP_LEN) {
                    next = E_STAND;
                } else if (mode == E_STEP && requested_mode == E_STAND) {
                    next = step_recovering() ? E_REST : E_NORMAL;
                }
                break;
            case E_ERROR:
                next = E_REST;
                break;
        }
    }

    if ((mode == E_STAND || next == E_STAND) && next != E_ERROR) {
        // 倒地起身允许大摆角和俯仰角，但无效姿态不能用于控制。
        if (!joints_fresh || !posture_valid)
            next = E_ERROR;
        else if (!remote_fresh)
            next = E_REST;
    }

    if (next != mode) {
        if (mode == E_STAND && next == E_NORMAL) normal_start_ms_ = now;
        state_entry_ = !(mode == E_STEP && next == E_NORMAL);
        step_getup_ = mode == E_STEP && next == E_STAND;
        // 台阶起身时双腿已在收腿，保持右腿控制和弹簧补偿。普通起身仍先左后右。
        if (next == E_STAND) stand_right_started_ = step_getup_;
        step_phase_ = step_phase::approach;
        restart_pending_ = next == E_ERROR;
        if (next == E_ERROR) stop_phase_ = stop_phase::idle;
        if (next == E_JUMP) {
            fsm_.jump_ = jump_phase::thrust;
            jump_lengths_.reset();
            fsm_.off_ground_flag = false;
            off_ground_ticks_ = on_ground_ticks_ = 0;
        }
    }

    if (next == E_JUMP && fsm_.jump_ == jump_phase::thrust) {
        if (c.left_leg_state.current_len > JUMP_THRUST_END_LEN &&
            c.right_leg_state.current_len > JUMP_THRUST_END_LEN) {
            fsm_.jump_ = jump_phase::takeoff;
            fsm_.off_ground_flag = true;
        }
    } else {
        off_ground_check(next);
        if (next == E_JUMP && !fsm_.off_ground_flag) fsm_.jump_ = jump_phase::landing;
    }
    if (next == E_JUMP && fsm_.jump_ == jump_phase::takeoff) {
        if (!joints_fresh)
            jump_lengths_.reset();
        else if (jump_lengths_.update(now, c.left_leg_state.current_len, c.right_leg_state.current_len))
            fsm_.jump_ = jump_phase::flight;
    }

    if (next == E_STEP) {
        if (step_phase_ == step_phase::approach) {
            leg_force_estimate();
            if (wheel_external_force_[0] > STEP_RESISTANCE_THRESHOLD ||
                wheel_external_force_[1] > STEP_RESISTANCE_THRESHOLD) {
                step_phase_ = step_phase::swing_back;
                state_entry_ = true;
            }
        }
        // 两腿后摆到位后才允许按腿长进入起身，收腿从检测到台阶时就开始。
        if (step_phase_ == step_phase::swing_back &&
            fabsf(wrap_angle(STEP_REAR_ANGLE - c.left_leg_state.current_rad)) <= STEP_REAR_ANGLE_TOL &&
            fabsf(wrap_angle(STEP_REAR_ANGLE - c.right_leg_state.current_rad)) <= STEP_REAR_ANGLE_TOL)
            step_phase_ = step_phase::retract;
    }

    chassis_command_data resolved{.mode = next};
    const bool driving = jump_mode(next) || next == E_NORMAL ||
        (next == E_STEP && step_phase_ == step_phase::approach);
    if (driving && !fsm_.off_ground_flag) {
        resolved.target_vel = 2.0f * std::clamp((float)remote.rc_l[1] / 800.0f, -1.0f, 1.0f);
        resolved.target_omega = -5.0f * std::clamp((float)remote.reserved / 660.0f, -1.0f, 1.0f);
        if (next == E_NORMAL)
            resolved.target_leg_vel = 0.3f * std::clamp((float)remote.rc_r[1] / 800.0f, -1.0f, 1.0f);
    }
    command_ = resolved;
}

void chassis_coor::off_ground_check(ctrl_enum mode)
{
    const bool driving_ready = OFF_GROUND_DETECTION_ENABLED && (mode == E_NORMAL || mode == E_STEP) &&
        static_cast<uint32_t>(bsp_time_get_ms() - normal_start_ms_) >= OFF_GROUND_NORMAL_DELAY_MS;
    // 主动跳跃由蹬伸腿长触发腾空，关闭自动离地检测后仍需确认着地。
    const bool check_jump = mode == E_JUMP && (OFF_GROUND_DETECTION_ENABLED || fsm_.off_ground_flag);
    if (!check_jump && !driving_ready) {
        fsm_.off_ground_flag = false;
        off_ground_ticks_ = on_ground_ticks_ = 0;
        return;
    }
    // 腾空时电机也反向抵消弹簧，着地判断应计入弹簧的竖直分量。
    const auto [left_force, right_force] = wheel_support_force_;
    if (!fsm_.off_ground_flag) {
        const float total_force = left_force + right_force;
        if (std::isfinite(total_force) && total_force < OFF_GROUND_FORCE_THRESHOLD)
            ++off_ground_ticks_;
        else off_ground_ticks_ = 0;
        if (off_ground_ticks_ >= GROUND_CONFIRM_TICKS) {
            fsm_.off_ground_flag = true;
            off_ground_ticks_ = on_ground_ticks_ = 0;
        }
    } else {
        if (std::isfinite(left_force) && std::isfinite(right_force) &&
            left_force > ON_GROUND_FORCE_THRESHOLD && right_force > ON_GROUND_FORCE_THRESHOLD)
            ++on_ground_ticks_;
        else on_ground_ticks_ = 0;
        if (on_ground_ticks_ >= GROUND_CONFIRM_TICKS) {
            fsm_.off_ground_flag = false;
            on_ground_ticks_ = 0;
        }
    }
}

void chassis_coor::chassis_scheduler()
{
    const auto& b = base_.get_data();
    const auto& c = chassis_.get_data();
    lqr_state_ = c.lqr_state;
    const float prev_left_len = left_cmd_.target_len;
    const float prev_right_len = right_cmd_.target_len;
    left_cmd_ = {};
    right_cmd_ = {};
    if (command_.mode == E_NORMAL && fsm_.off_ground_flag) {
        left_cmd_.target_len = prev_left_len;
        right_cmd_.target_len = prev_right_len;
    }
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

    switch (command_.mode) {
        case E_STAND: getup(); break;
        case E_NORMAL: base_chassis_ctrl(); break;
        case E_STEP: step_up(); break;
        case E_JUMP_READY: jump_ready(); break;
        case E_JUMP: jump_task(); break;
        case E_REST:
            if (stop_phase_ == stop_phase::retract) stop_retract();
            else if (!stopping()) rest();
            break;
        case E_ERROR: rest(); break;
    }
    state_entry_ = false;
}

void chassis_coor::getup()
{
    if (state_entry_) {
        if (step_getup_) {
            // 台阶后只清 PID，保留双腿的收腿轨迹，避免速度参考归零产生向外的制动力。
            left_leg_ctrl_->leg_clear();
            right_leg_ctrl_->leg_clear();
        } else {
            left_leg_ctrl_->leg_disable();
            right_leg_ctrl_->leg_disable();
        }
    }
    left_cmd_.target_len = right_cmd_.target_len = step_getup_ ? STEP_RETRACT_LEG_LEN : STAND_LEG_LEN;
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
    } else if (!fsm_.off_ground_flag) {
        constexpr float dt = 1.0f / WHEEL_CHASSIS_HZ;
        target_height_ = std::clamp(target_height_ + command_.target_leg_vel * dt, STAND_LEG_LEN, NORMAL_HEIGHT_MAX);
    }
    if (fsm_.off_ground_flag) {
        const float target_rad = STAND_LEG_RAD - lqr_state_.theta;
        left_cmd_.rad_error = wrap_angle(target_rad - left_cmd_.current_rad);
        right_cmd_.rad_error = wrap_angle(target_rad - right_cmd_.current_rad);
        return;
    }

    const float delta_h = get_step_height_diff();
    const float left_height = target_height_ - std::max(0.0f, delta_h);
    const float right_height = target_height_ - std::max(0.0f, -delta_h);
    left_cmd_.target_len = fabsf(lqr_state_.left_theta) < NORMAL_HEIGHT_COMP_ANGLE ?
                           left_height / cosf(lqr_state_.left_theta) : left_height;
    right_cmd_.target_len = fabsf(lqr_state_.right_theta) < NORMAL_HEIGHT_COMP_ANGLE ?
                            right_height / cosf(lqr_state_.right_theta) : right_height;
    left_cmd_.target_len = std::clamp(left_cmd_.target_len, LEG_LEN_MIN, LEG_LEN_MAX);
    right_cmd_.target_len = std::clamp(right_cmd_.target_len, LEG_LEN_MIN, LEG_LEN_MAX);
}

// 主动停机从实测腿长重新规划，清掉运行中可能尚未结束的伸腿轨迹。
void chassis_coor::stop_retract()
{
    if (state_entry_) {
        left_leg_ctrl_->leg_disable();
        right_leg_ctrl_->leg_disable();
    }
    left_cmd_.target_len = right_cmd_.target_len = STOP_LEG_LEN;
    left_cmd_.rad_error = wrap_angle(STOP_LEG_RAD - left_cmd_.current_rad);
    right_cmd_.rad_error = wrap_angle(STOP_LEG_RAD - right_cmd_.current_rad);
}

void chassis_coor::rest()
{
    if (!state_entry_) return;
    base_data_observer_->reset_wheel_odometry();
    leg_motion_distance_ = 0.0f;
    leg_motion_ready_ = false;
    support_ready_ = false;
    for (int i = 0; i < 2; ++i) {
        support_data_[i] = {};
        support_len_acc_[i].clear();
        support_theta_acc_[i].clear();
    }
    spring_force_ = {};
    wheel_support_force_ = {};
    left_leg_observer_->leg_clear();
    if (right_leg_observer_ != left_leg_observer_) right_leg_observer_->leg_clear();
    target_height_ = NORMAL_INIT_HEIGHT;
}

void chassis_coor::jump_ready()
{
    left_cmd_.target_len = right_cmd_.target_len = JUMP_READY_LEG_LEN;
}

void chassis_coor::jump_task()
{
    if (jump_thrusting()) return;
    if (!fsm_.off_ground_flag) {
        left_cmd_.target_len = right_cmd_.target_len = JUMP_LANDING_LEG_LEN;
        return;
    }

    left_cmd_.target_len = left_cmd_.current_len;
    right_cmd_.target_len = right_cmd_.current_len;
    const float target_rad = STAND_LEG_RAD - lqr_state_.theta;
    left_cmd_.rad_error = wrap_angle(target_rad - left_cmd_.current_rad);
    right_cmd_.rad_error = wrap_angle(target_rad - right_cmd_.current_rad);
}

void chassis_coor::step_up()
{
    const bool recovering = step_recovering();
    if (recovering && state_entry_) {
        // 清掉接近阶段的伸腿轨迹，本周期从两侧实测腿长重新规划收腿。
        left_leg_ctrl_->leg_disable();
        right_leg_ctrl_->leg_disable();
    }
    if (recovering || fsm_.off_ground_flag) {
        const float target_rad = recovering ? STEP_REAR_ANGLE : STAND_LEG_RAD - lqr_state_.theta;
        left_cmd_.rad_error = wrap_angle(target_rad - left_cmd_.current_rad);
        right_cmd_.rad_error = wrap_angle(target_rad - right_cmd_.current_rad);
    }

    left_cmd_.target_len = right_cmd_.target_len = recovering ? STEP_RETRACT_LEG_LEN : STEP_LEG_LEN;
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
    const bool balancing = lqr_active();
    const bool thrusting = jump_thrusting();
    if (lqr_ctrl_ && balancing) {
        const auto& b = base_.get_data();
        const uint32_t now = bsp_time_get_ms();
        const auto slow = [now](const Observer::motors& wheel) {
            return wheel.timestamp != 0 && now - wheel.timestamp <= WHEEL_FORCE_FEEDBACK_TIMEOUT_MS &&
                   std::abs(wheel.linear_velocity) < LQR_TRIM_SPEED;
        };
        const bool allow_trim = command_.mode == E_NORMAL && slow(b.motor_left) && slow(b.motor_right);
        lqr_ctrl_->lqr_enable(lqr_state_);
        lqr_ctrl_->lqr_clc_fitted(command_.target_vel, command_.target_omega, lqr_state_,
                                 left_cmd_.current_len, right_cmd_.current_len, !thrusting, allow_trim);
        output_.lqr = lqr_ctrl_->get_output();
        if constexpr (chassis_config::wheel_friction_enabled) {
            output_.lqr.T_w_l += wheel_friction_compensation(b.motor_left, now, chassis_config::left_wheel_friction);
            output_.lqr.T_w_r += wheel_friction_compensation(b.motor_right, now, chassis_config::right_wheel_friction);
        }
    } else if (lqr_ctrl_) {
        lqr_ctrl_->lqr_disable();
    }
    if (thrusting || !leg_active()) {
        left_leg_ctrl_->leg_disable();
        right_leg_ctrl_->leg_disable();
        return;
    }

    const bool right_active = !right_leg_waiting();
    const bool extending = stop_phase_ == stop_phase::extend;
    if (!std::isfinite(spring_force_.first) || (right_active && !std::isfinite(spring_force_.second)) ||
        (stopping() && (!std::isfinite(left_cmd_.current_len) || !std::isfinite(right_cmd_.current_len) ||
                        !std::isfinite(left_cmd_.current_speed) || !std::isfinite(right_cmd_.current_speed))) ||
        (balancing && !std::isfinite(lqr_state_.theta))) {
        output_ = {};
        command_ = {.mode = E_ERROR};
        stop_phase_ = stop_phase::idle;
        state_entry_ = true;
        left_leg_ctrl_->leg_disable();
        right_leg_ctrl_->leg_disable();
        return;
    }

    // 承重阶段，世界竖直向下的推力投影到腿平面（X 向前、Y 向下）。
    if (balancing) {
        constexpr float support_force = CAR_WEIGHT / 2.0f * 9.8f;
        const float fx = support_force * sinf(lqr_state_.theta);
        const float fy = support_force * cosf(lqr_state_.theta);
        const float left_gain = gravity_gain(left_cmd_.current_rad);
        const float right_gain = gravity_gain(right_cmd_.current_rad);
        left_cmd_.forward_x = left_gain * fx;
        left_cmd_.forward_y = left_gain * fy;
        right_cmd_.forward_x = right_gain * fx;
        right_cmd_.forward_y = right_gain * fy;
    }
    // 停机伸腿时按单腿长度平滑介入，区间两端斜率为零，MIT 零速阻尼全程生效。
    const auto spring_gain = [extending](float len) {
        if (!extending) return 1.0f;
        static_assert(STOP_SPRING_START_LEN < STOP_SPRING_END_LEN);
        const float u = std::clamp((len - STOP_SPRING_START_LEN) /
                                   (STOP_SPRING_END_LEN - STOP_SPRING_START_LEN), 0.0f, 1.0f);
        return STOP_SPRING_GAIN * (u * u * (3.0f - 2.0f * u));
    };
    left_cmd_.forward_force_L = -spring_gain(left_cmd_.current_len) * spring_force_.first;
    if (right_active) right_cmd_.forward_force_L = -spring_gain(right_cmd_.current_len) * spring_force_.second;

    const bool control_leg_angle = !balancing && !extending;
    left_leg_ctrl_->leg_enable();
    left_leg_ctrl_->leg_ctrl_clc(left_cmd_, !extending, control_leg_angle);
    output_.left_leg = left_leg_ctrl_->get_output();
    if (right_active) {
        right_leg_ctrl_->leg_enable();
        right_leg_ctrl_->leg_ctrl_clc(right_cmd_, !extending, control_leg_angle);
        output_.right_leg = right_leg_ctrl_->get_output();
    }
}

void chassis_coor::chassis_actuator()
{
    const bool balancing = lqr_active();
    const bool active = leg_active();
    const bool thrusting = jump_thrusting();
    float j1 = 0, j2 = 0, j3 = 0, j4 = 0;
    if (thrusting) {
        j1 = j4 = JUMP_THRUST_SMALL_TORQUE;
        j2 = j3 = JUMP_THRUST_BIG_TORQUE;
    } else if (active) {
        j1 = output_.right_leg.len_ctrl_small + output_.right_leg.rad_ctrl_small
            + output_.right_leg.forward_cod_small + output_.right_leg.forward_poly_small;
        j2 = output_.right_leg.len_ctrl_big + output_.right_leg.rad_ctrl_big
            + output_.right_leg.forward_cod_big + output_.right_leg.forward_poly_big;
        j3 = output_.left_leg.len_ctrl_big + output_.left_leg.rad_ctrl_big
            + output_.left_leg.forward_cod_big + output_.left_leg.forward_poly_big;
        j4 = output_.left_leg.len_ctrl_small + output_.left_leg.rad_ctrl_small
            + output_.left_leg.forward_cod_small + output_.left_leg.forward_poly_small;
    }
    if (balancing && lqr_ctrl_) {
        const auto [left_small, left_big] = vmc_pol_clc(
            left_cmd_.small_rad, left_cmd_.big_rad, output_.lqr.T_b_l, 0.0f);
        const auto [right_small, right_big] = vmc_pol_clc(
            right_cmd_.small_rad, right_cmd_.big_rad, output_.lqr.T_b_r, 0.0f);
        j1 += right_small;
        j2 += right_big;
        j3 += left_big;
        j4 += left_small;
    }
    const auto& b = base_.get_data();
    const uint32_t now = bsp_time_get_ms();
    static_assert(STOP_MIT_KD >= 0.0f && STOP_MIT_KD <= 5.0f);
    const bool extending = stop_phase_ == stop_phase::extend;
    const float kd = extending ? STOP_MIT_KD : 0.0f;
    const bool compensate = active && !thrusting && !extending;
    // 等待中的右腿可能被气弹簧带动，零目标力矩时也必须关掉速度摩擦补偿。
    const bool compensate_right = compensate && !right_leg_waiting();
    const auto send_joint = [now, kd](motor::dm *joint, const Observer::joints& feedback, bool friction,
                                      float torque, float dir, float& model_torque) {
        const bool fresh = feedback.timestamp != 0 && now - feedback.timestamp <= WHEEL_FORCE_FEEDBACK_TIMEOUT_MS
            && std::isfinite(feedback.vel_);
        const float omega = fresh ? feedback.vel_ : 0.0f;
        if (!std::isfinite(torque)) {
            joint->disable();
            model_torque = 0.0f;
            return;
        }
        const float limit = std::min(JOINT_TORQUE_LIMIT, joint->get_param()->t_max);
        // 支撑力反解使用模型力矩，电机内部摩擦补偿只加到发送命令。
        model_torque = std::clamp(torque, -limit, limit);
        const auto *params = friction && fresh && feedback.state == 1 ? &joint_friction : nullptr;
        const float sent = firc_feed::torque_command(model_torque, omega, params, limit);
        joint->control(0, 0, 0, kd, sent * dir);
    };
    send_joint(motors_.right_forward, b.j1, compensate_right, j1, J1_dir, right_applied_torque_.first);
    send_joint(motors_.right_back, b.j2, compensate_right, j2, J2_dir, right_applied_torque_.second);
    send_joint(motors_.left_back, b.j3, compensate, j3, J3_dir, left_applied_torque_.second);
    send_joint(motors_.left_forward, b.j4, compensate, j4, J4_dir, left_applied_torque_.first);
    // 轮轴力矩 N·m 转原始电流指令。
    constexpr float rotor_kt = WHEEL_ORIGINAL_TORQUE_CONSTANT / WHEEL_ORIGINAL_REDUCTION;
    constexpr float torque_to_current = WHEEL_MAX_RAW_CURRENT / (WHEEL_MAX_CURRENT * rotor_kt * WHEEL_REDUCTION);
    float left_current = balancing ? output_.lqr.T_w_l * torque_to_current : 0.0f;
    float right_current = balancing ? output_.lqr.T_w_r * torque_to_current : 0.0f;
    if (command_.mode == E_JUMP && fsm_.jump_ == jump_phase::flight) {
        left_current = jump_wheel_current(b.motor_left, now);
        right_current = jump_wheel_current(b.motor_right, now);
    }
    motors_.left->update(left_current * LEFT_MOTOR_DIR);
    motors_.right->update(right_current * RIGHT_MOTOR_DIR);
    if (restart_pending_) {
        restart();
        restart_pending_ = false;
    }

    debug_output(now);
}

// 按本周期实际执行的阶段报告，包含同属待机模式的各段停机动作。
const char *chassis_coor::debug_phase() const
{
    switch (command_.mode) {
        case E_REST:
            switch (stop_phase_) {
                case stop_phase::idle: return "待机（已撤力）";
                case stop_phase::retract: return "停机收腿";
                case stop_phase::extend: {
                    const bool left = left_cmd_.forward_force_L != 0.0f;
                    const bool right = right_cmd_.forward_force_L != 0.0f;
                    if (left && right) return "阻尼伸腿（双腿补偿）";
                    if (left) return "阻尼伸腿（左腿补偿）";
                    if (right) return "阻尼伸腿（右腿补偿）";
                    return "阻尼伸腿（无补偿）";
                }
                case stop_phase::wait_rest: return "已撤力，等待切回待机档";
            }
            break;
        case E_STAND: return right_leg_waiting() ? "起身（左腿）" : "起身（双腿）";
        case E_NORMAL: return "正常行驶";
        case E_STEP:
            switch (step_phase_) {
                case step_phase::approach: return "接近台阶";
                case step_phase::swing_back: return "上台阶后摆";
                case step_phase::retract: return "上台阶收腿";
            }
            break;
        case E_JUMP_READY: return "跳跃准备";
        case E_JUMP:
            switch (fsm_.jump_) {
                case jump_phase::thrust: return "跳跃蹬伸";
                case jump_phase::takeoff: return "跳跃起跳";
                case jump_phase::flight: return "跳跃腾空";
                case jump_phase::landing: return "跳跃落地";
            }
            break;
        case E_ERROR: return "故障保护（已撤力）";
    }
    return "未知状态";
}

// 状态逐周期检查，数值按固定周期异步输出，避免漏掉短于采样间隔的阶段。
void chassis_coor::debug_output(uint32_t now)
{
    const char *phase = debug_phase();
    const bool off_ground = fsm_.off_ground_flag;
    const bool slip = fsm_.slip_.active;
    if (std::strcmp(phase, last_debug_phase_) != 0 || off_ground != last_off_ground_ || slip != last_slip_) {
        const auto status = bsp_uart_printf_async(E_UART_1, "# %lu ms %s%s%s -> %s%s%s\r\n",
            static_cast<unsigned long>(now), last_debug_phase_, last_off_ground_ ? " 离地" : "",
            last_slip_ ? " 打滑" : "", phase, off_ground ? " 离地" : "", slip ? " 打滑" : "");
        if (status == BSP_STATUS_OK) {
            last_debug_phase_ = phase;
            last_off_ground_ = off_ground;
            last_slip_ = slip;
        }
    }

    if (++leg_debug_ticks_ < LEG_LEN_TD_DEBUG_DIV) return;
    leg_debug_ticks_ = 0;
    const auto& b = base_.get_data();
    const auto& c = chassis_.get_data();
    const auto fresh = [now](const Observer::joints& j) {
        return j.timestamp != 0 && now - j.timestamp <= WHEEL_FORCE_FEEDBACK_TIMEOUT_MS;
    };
    const bool left = fresh(b.j3) && fresh(b.j4);
    const bool right = fresh(b.j1) && fresh(b.j2);
    // J1～J4 反馈扭矩 (N·m)、左/右腿长 (m)、左/右腿长速度 (m/s)，伸长为正。
    bsp_uart_printf_async(E_UART_1, "%.5f,%.5f,%.5f,%.5f\r\n",
        fresh(b.j1) ? b.j1.torque : NAN, fresh(b.j2) ? b.j2.torque : NAN,
        left ? c.left_leg_state.current_len : NAN, right ? c.right_leg_state.current_len : NAN);
}
