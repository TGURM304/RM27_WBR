//
// Created by KLnormal on 2026/11/3.
//

#include "chassis_task.h"
#include "chassis_data_conifg.h"
#include "gas_spring_test.h"
#include "bsp/led.h"
#include "bsp/time.h"
#include "bsp/uart.h"
#include "music/music.h"
#include "motor/dji.h"
#include "motor/dm.h"
#include "ins/ins.h"
#include "rc/dr16.h"
#include "utils/os.h"
#include <cstdio>
#include <cstring>

namespace {
constexpr auto test_uart = E_UART_1;
constexpr uint32_t status_period_ms = 1000;
static_assert(GS_DATA_COLLECTION_ENABLE == 0 || GS_DATA_COLLECTION_ENABLE == 1);
static_assert(sizeof(spring_test::Frame) <= BSP_UART_BUFFER_SIZE);

template <uint8_t SlaveId>
motor::dm::param_t joint_param() {
    static_assert(SlaveId <= 0x0Fu, "DM slave_id must be 0x00-0x0F: bits 4-7 overlap ERR in feedback byte D[0]");
    return {.slave_id = SlaveId, .master_id = static_cast<uint8_t>(SlaveId + 0x10),
            .port = E_CAN_2, .mode = motor::dm::MIT,
            .p_max = 3.141593f, .v_max = 45.0f, .t_max = 40.0f};
}

// 准备中黄、可确认绿、采集中蓝、完成青、故障红。异步提示不阻塞控制周期。
void indicate(spring_test::Stage stage) {
    using enum spring_test::Stage;
    static constexpr music::tone_t ready_tone[] = {{3200, 100}};
    static constexpr music::tone_t finish_tone[] = {{3200, 90}, {0, 60}, {4200, 90}};
    static constexpr music::tone_t stop_tone[] = {{1000, 250}};
    switch (stage) {
        case idle: bsp_led_set(15, 15, 15); break;
        case ready: bsp_led_set(0, 60, 0); music::play(ready_tone); break;
        case extend:
        case shorten: bsp_led_set(0, 0, 60); break;
        case complete:
        case done: bsp_led_set(0, 50, 50); music::play(finish_tone); break;
        case aborted: bsp_led_set(60, 0, 0); music::play(stop_tone); break;
        default: bsp_led_set(45, 25, 0); break;
    }
}

// 只在首次中断时取证。此后电机失能会改变反馈，不能再据此推断原始故障。
const char* fault_reason(const spring_test::Frame& f, spring_test::Stage stage,
                         bool can_ok, bool ins_ok) {
    using spring_test::Fault;
    using spring_test::Stage;
    switch (f.fault) {
        case Fault::stop: return "遥控拨杆退出当前阶段，手动中止";
        case Fault::remote: return "遥控器无有效数据或断联达到 100 ms";
        case Fault::joint:
            return can_ok ? "关节反馈超时、状态异常或数据无效" : "CAN2 发送失败或总线关闭";
        case Fault::posture:
            if (!ins_ok) return "惯导未就绪";
            return !(fabsf(f.pitch) < BODY_PITCH_SAFE) ? "机身俯仰角越界或无效" : "机身横滚角越界或无效";
        case Fault::geometry:
            if (!(f.length > 0.115f && f.length < 0.45f)) return "腿长越界或无效";
            if (!(fabsf(f.speed) < 1.0f)) return "腿长速度越界或无效";
            if (!(fabsf(f.omega) < 6.0f)) return "腿摆角速度越界或无效";
            if (stage == Stage::retract && f.group % 2 && std::isfinite(f.phi))
                return "后摆起始角超出允许范围或机构解算异常";
            return "腿部角度、气弹簧或 VMC 解算异常";
        case Fault::tracking:
            if (stage == Stage::unload || fabsf(f.length - f.ref_len) > 0.045f)
                return "腿长跟踪偏差超过 45 mm";
            return stage == Stage::extend || stage == Stage::shorten
                ? "采样摆角跟踪偏差超过 10 度" : "摆角跟踪偏差超过 30 度";
        case Fault::timeout:
            return stage == Stage::ready ? "等待遥控确认超时" : "动作阶段超时，未按时到位";
        case Fault::limit: return "连续 100 个周期限幅，检查腿长 PID、摆角力矩和关节力矩";
        case Fault::timing: return "底盘控制周期间隔超过 5 ms";
        case Fault::none: break;
    }
    return "未知中断";
}

// 调试模式每秒发送 OK。两种模式均在中断当拍立即上报并每秒重发同一条故障记录。
void report_status(const spring_test::Frame& f, spring_test::Stage previous,
                   const motor::dm::feedback_t (&fb)[4], bool can_ok, bool ins_ok) {
    using spring_test::Stage;
    static constexpr const char* stages[] = {
        "待机", "收腿", "后摆", "等待确认", "伸腿", "缩腿", "回摆", "回位", "卸力", "组完成", "中断", "全部完成"
    };
    static_assert(std::size(stages) == static_cast<unsigned>(Stage::done) + 1);
    static char message[BSP_UART_BUFFER_SIZE] = "OK\r\n";
    static uint32_t sent_ms;
    static bool sent = false;
    if (f.stage == Stage::aborted && previous != Stage::aborted) {
        char detail[160]{};
        if (f.fault == spring_test::Fault::joint) {
            const auto age = [&](unsigned i) { return static_cast<unsigned>(f.ms - fb[i].timestamp); };
            std::snprintf(detail, sizeof(detail),
                " | J1-J4 状态=%u/%u/%u/%u 反馈间隔=%u/%u/%u/%u ms",
                unsigned(fb[0].err), unsigned(fb[1].err), unsigned(fb[2].err), unsigned(fb[3].err),
                age(0), age(1), age(2), age(3));
        }
        std::snprintf(message, sizeof(message),
            "[GS-ERR] E%02u %u ms %c组 %s腿 %s | %s%s | 失能锁定，排障后重启\r\n",
            unsigned(f.fault), unsigned(f.ms), 'A' + int(f.group), f.group < 2 ? "左" : "右",
            stages[unsigned(previous)], fault_reason(f, previous, can_ok, ins_ok), detail);
    } else if (sent && f.ms - sent_ms < status_period_ms) return;
    sent = true;
    sent_ms = f.ms;
    bsp_uart_send_async(test_uart, reinterpret_cast<const uint8_t*>(message), std::strlen(message));
}
}

[[noreturn]] void chassis_task(void *) {
    motor::dm joint[] = {{"j1", joint_param<1>()}, {"j2", joint_param<2>()},
                         {"j3", joint_param<3>()}, {"j4", joint_param<4>()}};
    motor::dji right("right", motor::dji::M3508, {1, E_CAN_1, motor::dji::CURRENT});
    motor::dji left("left", motor::dji::M3508, {2, E_CAN_1, motor::dji::CURRENT});
    for(auto &motor : joint) {
        motor.init();
        motor.enable();
    }
    right.init();
    left.init();
    right.enable();
    left.enable();
    spring_test::Experiment test;
    Observer::Leg_observer legs(20.0f);
    constexpr float dir[] = {J1_dir, J2_dir, J3_dir, J4_dir};
    constexpr float offset[] = {J1_OFFSET, J2_OFFSET, J3_OFFSET, J4_OFFSET};
    uint32_t seq = 0;
    auto last_can = bsp_can_stats(E_CAN_2);
    auto previous = spring_test::Stage::idle;
    indicate(previous);
    TickType_t wake_time = xTaskGetTickCount();
    for (;;) {
        const auto remote = rc::dr16::state();
        motor::dm::feedback_t fb[4];
        const auto lock = bsp_sys_enter_critical();
        for (int i = 0; i < 4; ++i) fb[i] = joint[i].feedback;
        const float pitch = ins::data()->pitch, roll = ins::data()->roll;
        bsp_sys_exit_critical(lock);
        const uint32_t now = bsp_time_get_ms();
        float pos[4];
        const auto can = bsp_can_stats(E_CAN_2);
        const bool can_ok = can.tx_error_count == last_can.tx_error_count && can.bus_off_count == last_can.bus_off_count;
        bool valid = can_ok;
        last_can = can;
        for (int i = 0; i < 4; ++i) {
            valid &= fb[i].timestamp != 0 && now - fb[i].timestamp <= WHEEL_FORCE_FEEDBACK_TIMEOUT_MS &&
                     fb[i].err == 1 && std::isfinite(fb[i].pos) && std::isfinite(fb[i].vel);
            pos[i] = offset[i] + dir[i] * fb[i].pos;
        }
        legs.leg_tick(pos[3], pos[2], pos[0], pos[1]);
        const auto [l, r] = legs.get_leg_data();
        const int small = test.left() ? 3 : 0, big = test.left() ? 2 : 1;
        const bool ins_ok = ins::ready();
        auto frame = test.update({now, remote.timestamp, remote.s_l, remote.s_r, valid, ins_ok,
                                  pitch, roll, test.left() ? l : r, fb[small].timestamp, fb[big].timestamp,
                                  dir[small] * fb[small].torque, dir[big] * fb[big].torque});
        if constexpr (GS_DATA_COLLECTION_ENABLE) frame.cmd_ms = bsp_time_get_ms();
        if (frame.stage == spring_test::Stage::aborted) {
            // 故障当拍切断 MIT 控制帧，持续请求失能，避免单帧丢失后仍保持上次力矩。
            for (auto& motor : joint) motor.disable();
            if (previous != frame.stage) {
                left.disable();
                right.disable();
            }
        } else {
            float torque[4]{};
            torque[small] = frame.cmd_small * dir[small];
            torque[big] = frame.cmd_big * dir[big];
            for (int i = 0; i < 4; ++i) joint[i].control(0, 0, 0, 0, torque[i]);
            left.update(0);
            right.update(0);
        }

        // 先下发电机指令。额外记录阶段切换，失能当拍保留最后一帧，之后只重发故障文本。
        const bool aborted = frame.stage == spring_test::Stage::aborted;
        if constexpr (GS_DATA_COLLECTION_ENABLE) {
            if (frame.stage != previous || (!aborted && now % (WHEEL_CHASSIS_HZ / GS_SAMPLE_HZ) == 0)) {
                frame.seq = seq++;
                spring_test::seal(frame);
                bsp_uart_send_async(test_uart, reinterpret_cast<const uint8_t*>(&frame), sizeof(frame));
            }
        }
        if (!GS_DATA_COLLECTION_ENABLE || aborted)
            report_status(frame, previous, fb, can_ok, ins_ok);
        if (previous != frame.stage) {
            indicate(frame.stage);
            previous = frame.stage;
        }
        vTaskDelayUntil(&wake_time, configTICK_RATE_HZ / WHEEL_CHASSIS_HZ);
    }
}
