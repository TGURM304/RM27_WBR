#include "gas_spring_test.h"
#include "alg/gas_spring.h"
#include "leg_vmc.h"
#include <algorithm>
#include <cmath>
#include <numbers>

namespace spring_test {
namespace {
constexpr float dt = 1.0f / WHEEL_CHASSIS_HZ;
constexpr float pi = std::numbers::pi_v<float>;
static_assert(WHEEL_CHASSIS_HZ == 1000 && WHEEL_CHASSIS_HZ % GS_SAMPLE_HZ == 0);
static_assert(GS_LEN_MIN >= LEG_LEN_MIN && GS_LEN_MIN < GS_LEN_MAX && GS_LEN_MAX <= LEG_LEN_MAX);
static_assert(GS_SPEED > 0 && GS_ROUNDS > 0);
static_assert(GS_COMP_RAMP_MS > 0);
static_assert(GS_LEN_PID_LIMIT > 0);
static_assert(GS_ANGLE_TOL < GS_SWEEP_ERR_LIMIT && GS_SWEEP_ERR_LIMIT < GS_SWING_ERR_LIMIT);

float wrap(float angle) {
    return atan2f(sinf(angle), cosf(angle));
}

// 对腿长或展开后的摆角做梯形速度规划，按剩余距离提前减速。
void ramp(float& pos, float& vel, float end, float vmax, float acc) {
    const float delta = end - pos;
    const float desired = copysignf(std::min(vmax, sqrtf(2 * acc * fabsf(delta))), delta);
    vel += std::clamp(desired - vel, -acc * dt, acc * dt);
    if (fabsf(delta) <= fabsf(vel * dt)) {
        pos = end;
        vel = 0;
    } else pos += vel * dt;
}

Fault check(const Input& in) {
    const auto& leg = in.leg;
    if (!in.remote_ms || in.ms - in.remote_ms >= 100u) return Fault::remote;
    if (!in.joints_ok || !in.small_ms || !in.big_ms ||
        in.ms - in.small_ms > WHEEL_FORCE_FEEDBACK_TIMEOUT_MS ||
        in.ms - in.big_ms > WHEEL_FORCE_FEEDBACK_TIMEOUT_MS ||
        !std::isfinite(in.small_nm) || !std::isfinite(in.big_nm)) return Fault::joint;
    if (!in.ins_ok || !(fabsf(in.pitch) < BODY_PITCH_SAFE && fabsf(in.roll) < BODY_PITCH_SAFE))
        return Fault::posture;
    if (!(leg.leg_len > 0.115f && leg.leg_len < 0.45f && fabsf(leg.leg_len_dot) < 1.0f &&
          fabsf(leg.leg_phi_dot) < 6.0f && std::isfinite(leg.leg_phi) &&
          std::isfinite(leg.joint_small) && std::isfinite(leg.joint_big))) return Fault::geometry;
    return Fault::none;
}
}

void seal(Frame& f) {
    const auto* bytes = reinterpret_cast<const unsigned char*>(&f);
    uint32_t crc = 0xffffffffu;
    for (unsigned i = 0; i < sizeof(f) - sizeof(f.crc); ++i) {
        crc ^= bytes[i];
        for (int bit = 0; bit < 8; ++bit)
            crc = (crc >> 1) ^ ((crc & 1) ? 0xedb88320u : 0u);
    }
    f.crc = ~crc;
}

void Experiment::enter(Stage stage, uint32_t ms) {
    stage_ = stage;
    entered_ = ms;
    stable_ = neutral_ = 0;
}

void Experiment::abort(Fault fault, uint32_t ms) {
    fault_ = fault;
    enter(Stage::aborted, ms);
}

// 一次尝试只执行一组。完成后先保持原组号，收到双下档再选下一组。
void Experiment::advance(const Input& in) {
    // 中断后锁存首次故障，只有重启重建实验对象才能再次使能。
    if (stage_ == Stage::aborted) return;
    const auto& leg = in.leg;
    const auto now = in.ms;
    const bool neutral = in.sl == -1 && in.sr == -1;
    const bool prepare = in.sl == 0 && in.sr == -1;
    const bool run = in.sl == 0 && in.sr == 0;
    const auto fault = check(in);
    if (!active()) {
        if (fault != Fault::none) {
            // 上电时等待首批有效反馈。待机确认或实验启动后，反馈异常也要失能。
            if (neutral_ >= 100 || attempt_ != 0) return abort(fault, now);
            neutral_ = 0;
            return;
        }
        if (stage_ == Stage::done) return;
        if (neutral) {
            if (stage_ == Stage::complete) {
                ++group_;
                enter(Stage::idle, now);
                return; // 切换侧别后重新采集反馈
            }
            fault_ = Fault::none;
            neutral_ = std::min(neutral_ + 1, 100u);
        } else if (stage_ == Stage::idle && neutral_ >= 100 && prepare) {
            ++attempt_;
            started_ = now;
            round_ = limited_ = 0;
            fault_ = Fault::none;
            // 准备轨迹从实测位置平滑起步，回位目标限制在实验行程内。
            len_ = leg.leg_len;
            start_len_ = std::clamp(len_, GS_LEN_MIN, GS_LEN_MAX);
            phi_ = start_phi_ = leg.leg_phi;
            speed_ = omega_ = 0;
            len_pid_.clear();
            speed_pid_.clear();
            rad_pid_.clear();
            omega_pid_.clear();
            enter(Stage::retract, now);
        } else neutral_ = 0;
        return;
    }
    if (fault != Fault::none) return abort(fault, now);
    if (now - last_ms_ > 5u) return abort(Fault::timing, now);
    if ((!prepare && !run) || (stage_ >= Stage::extend && !run))
        return abort(Fault::stop, now);
    const auto elapsed = now - entered_;
    if (elapsed > (stage_ == Stage::ready ? GS_READY_TIMEOUT_MS : GS_MOVE_TIMEOUT_MS))
        return abort(Fault::timeout, now);

    const bool extended = stage_ == Stage::extend;
    const float goal = stage_ == Stage::recover ? start_len_ : (extended ? GS_LEN_MAX : GS_LEN_MIN);
    const bool sweeping = extended || stage_ == Stage::shorten;
    const bool hold_angle = fixed() && stage_ >= Stage::raise && stage_ <= Stage::lower;
    if (stage_ == Stage::unload) {
        if (fabsf(leg.leg_len - start_len_) > 0.045f) return abort(Fault::tracking, now);
        stable_ = elapsed >= 500u && fabsf(leg.leg_len_dot) < 0.015f ? stable_ + 1 : 0;
        if (stable_ >= GS_HOLD_MS) enter(group_ == 3 ? Stage::done : Stage::complete, now);
        return;
    }
    ramp(len_, speed_, goal, sweeping ? GS_SPEED : GS_PREP_SPEED, sweeping ? GS_SWEEP_ACCEL : GS_ACCEL);
    if (hold_angle) {
        // 正向展开到 +π，与 -π 等价，避免在后方跨界时反向绕行。
        const float target = stage_ == Stage::lower ? start_phi_ : pi;
        ramp(phi_, omega_, target, GS_SWING_SPEED, GS_SWING_ACCEL);
    } else phi_ = leg.leg_phi;
    const float err = fabsf(leg.leg_len - len_);
    const float angle_err = fabsf(wrap(phi_ - leg.leg_phi));
    const float angle_limit = sweeping ? GS_SWEEP_ERR_LIMIT : GS_SWING_ERR_LIMIT;
    if (err > 0.045f || (hold_angle && angle_err > angle_limit))
        return abort(Fault::tracking, now);
    const bool settled = len_ == goal && err <= GS_LEN_TOL && fabsf(leg.leg_len_dot) < 0.015f &&
        (!hold_angle || (omega_ == 0 && angle_err <= GS_ANGLE_TOL && fabsf(leg.leg_phi_dot) < 0.12f));
    stable_ = settled ? std::min(stable_ + 1, GS_HOLD_MS) : 0;
    if (stage_ == Stage::ready) {
        // 失稳时退回准备阶段，须重新稳定并收到新的拨杆确认。
        if (!settled) {
            enter(fixed() ? Stage::raise : Stage::retract, now);
        } else if (run) {
            round_ = 1;
            enter(Stage::extend, now);
        }
        return;
    }
    if (stable_ < GS_HOLD_MS || (stage_ < Stage::ready && !prepare)) return;
    switch (stage_) {
        case Stage::retract:
            if (fixed()) {
                start_phi_ = phi_ = pi + wrap(leg.leg_phi - pi);
                if (start_phi_ < pi / 2 - 0.10f || start_phi_ > pi + 0.2f)
                    return abort(Fault::geometry, now);
                enter(Stage::raise, now);
            } else enter(Stage::ready, now);
            break;
        case Stage::raise: enter(Stage::ready, now); break;
        case Stage::extend: enter(Stage::shorten, now); break;
        case Stage::shorten:
            if (round_ < GS_ROUNDS) {
                ++round_;
                enter(Stage::extend, now);
            } else enter(fixed() ? Stage::lower : Stage::recover, now);
            break;
        case Stage::lower: enter(Stage::recover, now); break;
        case Stage::recover: enter(Stage::unload, now); break;
        default: break;
    }
}

void Experiment::control(const Input& in, Frame& f) {
    if (stage_ == Stage::unload) {
        // 恢复起始腿长后缓慢卸力，保留轴向阻尼直至静止。
        const float scale = std::max(0.f, 1.0f - (in.ms - entered_) / 500.0f);
        const auto [s, b] = vmc_pol_clc(in.leg.joint_small, in.leg.joint_big, 0, -300 * in.leg.leg_len_dot);
        f.cmd_small = std::clamp(scale * last_small_ + s, -JOINT_TORQUE_LIMIT, JOINT_TORQUE_LIMIT);
        f.cmd_big = std::clamp(scale * last_big_ + b, -JOINT_TORQUE_LIMIT, JOINT_TORQUE_LIMIT);
        return;
    }
    const auto& leg = in.leg;
    // 伸腿为正，补偿力与气弹簧的实际推力反向。只限腿长 PID，合力直接送入 VMC。
    const float spring = gas_spring::force(f.beta);
    if (!std::isfinite(spring)) return abort(Fault::geometry, in.ms);
    const float gain = std::min(1.0f, float(in.ms - started_) / GS_COMP_RAMP_MS);
    const float compensation_force = -gain * spring;
    // 实验轨迹已经给出平滑的位置和速度参考，沿用正常控制的速度前馈与位置纠偏。
    const float target_speed = speed_ + len_pid_.update(leg.leg_len, len_, dt);
    const float pid_request = speed_pid_.update(leg.leg_len_dot, target_speed, dt);
    const float pid_force = std::clamp(pid_request, -GS_LEN_PID_LIMIT, GS_LEN_PID_LIMIT);
    const float vmc_force = pid_force + compensation_force;
    float moment = 0;
    if (fixed() && stage_ >= Stage::raise && stage_ <= Stage::lower) {
        const float target_omega = rad_pid_.update(0, wrap(phi_ - leg.leg_phi), dt);
        moment = omega_pid_.update(leg.leg_phi_dot, target_omega, dt);
    }
    const auto [s, b] = vmc_pol_clc(leg.joint_small, leg.joint_big,
        moment, vmc_force);
    if (!std::isfinite(s) || !std::isfinite(b)) return abort(Fault::geometry, in.ms);
    f.limited = fabsf(pid_request) >= GS_LEN_PID_LIMIT || fabsf(moment) >= GS_MOMENT_LIMIT ||
                fabsf(s) >= JOINT_TORQUE_LIMIT || fabsf(b) >= JOINT_TORQUE_LIMIT;
    limited_ = f.limited ? limited_ + 1 : 0;
    if (limited_ >= 100) return abort(Fault::limit, in.ms);
    f.cmd_small = last_small_ = std::clamp(s, -JOINT_TORQUE_LIMIT, JOINT_TORQUE_LIMIT);
    f.cmd_big = last_big_ = std::clamp(b, -JOINT_TORQUE_LIMIT, JOINT_TORQUE_LIMIT);
}

Frame Experiment::update(const Input& in) {
    Frame f{};
    f.group = group_;
    advance(in);
    last_ms_ = in.ms;
    const auto& leg = in.leg;
    constexpr float a = LEG_LEN_AG, b = LEG_LEN_GW;
    f.beta = acosf(std::clamp((a*a + b*b - leg.leg_len*leg.leg_len) / (2*a*b), -1.f, 1.f));
    if (active()) control(in, f);
    f.ms = in.ms;
    f.small_ms = in.small_ms;
    f.big_ms = in.big_ms;
    f.attempt = attempt_;
    f.stage = stage_;
    f.round = round_;
    f.fault = fault_;
    f.length = leg.leg_len;
    f.ref_len = len_;
    f.speed = leg.leg_len_dot;
    f.ref_speed = speed_;
    f.phi = leg.leg_phi;
    f.ref_phi = wrap(phi_);
    f.omega = leg.leg_phi_dot;
    f.pitch = in.pitch;
    f.roll = in.roll;
    f.small = leg.joint_small;
    f.big = leg.joint_big;
    f.fb_small = in.small_nm;
    f.fb_big = in.big_nm;
    const auto feedback = vmc_pol_inverse(f.small, f.big, f.fb_small, f.fb_big);
    const auto command = vmc_pol_inverse(f.small, f.big, f.cmd_small, f.cmd_big);
    f.fb_force = feedback.second;
    f.fb_moment = feedback.first;
    f.cmd_force = command.second;
    f.cmd_moment = command.first;
    return f;
}
}
