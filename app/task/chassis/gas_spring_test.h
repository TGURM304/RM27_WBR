#pragma once

#include <cstdint>
#include <numbers>
#include "controller/pid.h"
#include "leg_data_observer.h"

// 单位 m、s、rad、N。先小行程检查间隙，再使用全行程。
#define GS_LEN_MIN 0.175f
#define GS_LEN_MAX 0.330f
#define GS_SPEED 0.020f
#define GS_ACCEL 0.10f
#define GS_SWEEP_ACCEL 0.12f  // 20 mm/s 时制动距离约 1.67 mm，端点半箱内保留匀速样本
#define GS_PREP_SPEED 0.040f
#define GS_SWING_SPEED 0.35f
#define GS_SWING_ACCEL 0.70f
#define GS_ROUNDS 3u
// 1：USART1 采集 GS01，故障后只报错。0：仅发送 OK 和故障文本。
#ifndef GS_DATA_COLLECTION_ENABLE
#define GS_DATA_COLLECTION_ENABLE 1
#endif
#define GS_SAMPLE_HZ 200u
#define GS_HOLD_MS 300u
#define GS_COMP_RAMP_MS 100u
#define GS_READY_TIMEOUT_MS 30000u
#define GS_MOVE_TIMEOUT_MS 18000u
#define GS_LEN_PID_LIMIT 80.0f  // N，腿长 PID 输出，不含气弹簧补偿
#define GS_MOMENT_LIMIT 18.0f
#define GS_LEN_TOL 0.005f
#define GS_ANGLE_TOL 0.055f
#define GS_SWING_ERR_LIMIT (30.0f * std::numbers::pi_v<float> / 180.0f)
#define GS_SWEEP_ERR_LIMIT (10.0f * std::numbers::pi_v<float> / 180.0f)

namespace spring_test {
enum class Stage : uint32_t {
    idle, retract, raise, ready, extend, shorten, lower, recover, unload, complete, aborted, done
};
enum class Fault : uint32_t {
    none, stop, remote, joint, posture, geometry, tracking, timeout, limit, timing
};

struct Input {
    uint32_t ms, remote_ms;
    int sl, sr;
    bool joints_ok, ins_ok;
    float pitch, roll;
    Observer::leg_data leg;
    uint32_t small_ms, big_ms;
    float small_nm, big_nm; // DM 反馈换到模型方向
};

// USART1 小端固定帧。组号从 0 开始，attempt 为本次上电的尝试序号。
struct Frame {
    uint32_t magic = 0x31305347u; // GS01
    uint32_t seq, ms, small_ms, big_ms, cmd_ms, attempt, group;
    Stage stage;
    uint32_t round;
    Fault fault;
    uint32_t limited;
    float length, ref_len, speed, ref_speed, phi, ref_phi, omega, pitch, roll;
    float small, big, fb_small, fb_big, cmd_small, cmd_big;
    float fb_force, fb_moment, cmd_force, cmd_moment, beta;
    uint32_t crc;
};
static_assert(sizeof(Frame) == 132);
void seal(Frame& f);

class Experiment {
public:
    bool left() const { return group_ < 2; }
    Frame update(const Input& in);

private:
    void enter(Stage stage, uint32_t ms);
    void abort(Fault fault, uint32_t ms);
    void advance(const Input& in);
    void control(const Input& in, Frame& out);
    bool fixed() const { return group_ % 2 != 0; }
    bool active() const { return stage_ >= Stage::retract && stage_ <= Stage::unload; }

    Stage stage_ = Stage::idle;
    Fault fault_ = Fault::none;
    uint32_t group_ = 0, attempt_ = 0, round_ = 0, entered_ = 0, last_ms_ = 0;
    uint32_t started_ = 0;
    unsigned stable_ = 0, neutral_ = 0, limited_ = 0;

    float len_ = 0, speed_ = 0, phi_ = 0, omega_ = 0, start_phi_ = 0;
    float start_len_ = 0, last_small_ = 0, last_big_ = 0;

    // 实机调试的串级 PID，腿长闭环力在叠加气弹簧补偿前限幅至 ±80 N。
    controller::pid len_pid_{12, 0, 0, 0, 0.65f};
    controller::pid speed_pid_{300, 30, 0, 150, 180};
    controller::pid rad_pid_{10, 0, 0, 0, 5};
    controller::pid omega_pid_{10, 1, 0, 8, GS_MOMENT_LIMIT};
};
}
