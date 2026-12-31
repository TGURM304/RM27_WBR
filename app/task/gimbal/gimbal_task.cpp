//
// Created by klnormal on 12/29/26.
//

#include "gimbal_task.h"
#include "gimbal_ctrl.h"
#include "gimbal_config.h"
#include "bsp/time.h"
#include "rc/dr16.h"
#include "utils/os.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace {
// DR16 有效范围 ±660，扣除中位死区后线性映射至 ±1。
float stick(int16_t raw) {
    const int travel = std::max(0, std::abs(raw) - TEST_RC_DEADBAND);
    return std::copysign(std::min(1.0f, travel / (660.0f - TEST_RC_DEADBAND)), float(raw));
}

// 上电、遥控断联或带杆切入后，必须退出上档并在回中时重新切入。
enum class test_state { locked, ready, active };

void select_test(test_state &state, bool online, int8_t sw, bool centered) {
    if (!online) state = test_state::locked;
    else if (sw != 1) state = test_state::ready;
    else if (state == test_state::ready) state = centered ? test_state::active : test_state::locked;
}

bool dji_online(const motor::dji &motor) {
    const auto stamp = motor.state().timestamp;
    return stamp != 0 && bsp_time_get_ms() - stamp <= TEST_DJI_TIMEOUT_MS;
}
}

[[noreturn]] void gimbal_task(void *) {
    static_assert(LEFT_FRIC_ID != RIGHT_FRIC_ID);
    motor::dji left_fric("left_fric", motor::dji::M3508,
                         {LEFT_FRIC_ID, DJI3508_CAN_PORT, motor::dji::CURRENT}, TEST_DJI_TIMEOUT_MS);
    motor::dji right_fric("right_fric", motor::dji::M3508,
                          {RIGHT_FRIC_ID, DJI3508_CAN_PORT, motor::dji::CURRENT}, TEST_DJI_TIMEOUT_MS);
    motor::dji yaw("yaw_motor", motor::dji::GM6020, {0x01, YAW_CAN_PORT, motor::dji::CURRENT}, TEST_DJI_TIMEOUT_MS);
    motor::dm pitch("pitch_motor", {.slave_id = PIT_SLAVE_ID, .master_id = PIT_MASTER_ID,
        .port = PIT_CAN_PORT, .mode = motor::dm::MIT, .p_max = 12.5f, .v_max = 30.0f, .t_max = 10.0f});
    left_fric.init();
    right_fric.init();

    // 4310 上电失能，调试时由任务单独发送 MIT 零力矩指令。
    pitch.init();
    pitch.disable();

    // 切档目标和控制器共用同一帧 INS 数据。
    auto imu = ins::state();
    Gimbal::gimbal_ctrl gimbal(&imu, &yaw, nullptr);
    gimbal.gimbal_init();
    gimbal.param_set({}, {}, YAW_SMC);

    constexpr float fric_cmd_per_nm = FRIC_MAX_CMD / (FRIC_MAX_CURRENT * FRIC_KT);
    test_state head = test_state::locked, wheels = test_state::locked;
    Gimbal::target target{};
    constexpr float dt = 0.001f;
    TickType_t wake_time = xTaskGetTickCount();
    for (;;) {
        const auto remote = rc::dr16::state();
        const bool online = remote.timestamp != 0 && bsp_time_get_ms() - remote.timestamp < TEST_RC_TIMEOUT_MS;
        const float yaw_input = -stick(remote.rc_r[0]);
        const bool was_active = head == test_state::active;
        select_test(head, online, remote.s_l, yaw_input == 0.0f);

        if (head == test_state::active) {
            imu = ins::state();
            if (!ins::ready() || !std::isfinite(imu.yaw) || !std::isfinite(imu.gyro[2]) || !dji_online(yaw)) {
                head = test_state::locked;
            } else if (!was_active) {
                // 切入当帧直接锁定当前航向，首帧不积分，也不沿用上次目标。
                target.tar_yaw = imu.yaw;
                gimbal.gimbal_enable();
                pitch.enable();
            } else {
                target.tar_yaw = std::remainder(target.tar_yaw + 5*
                    yaw_input * YAW_RC_RATE * dt,
                                                2.0f * std::numbers::pi_v<float>);
            }
        }

        if (head == test_state::active) {
            gimbal.ctrl_clc(target);
            gimbal.forward_feed();
            gimbal.update();
            // 不接入 Pitch 双环和重力补偿，Kp、Kd 和前馈力矩均为零。
            pitch.control(0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        } else {
            if (was_active) gimbal.gimbal_disable();
            // 退出时立即失能，若新鲜反馈仍显示使能则补发。
            const auto pit = pitch.state();
            if (was_active || (pit.err == 1 && pit.timestamp != 0 &&
                               bsp_time_get_ms() - pit.timestamp <= PIT_FEEDBACK_TIMEOUT_MS))
                pitch.disable();
        }

        const float fric_input = stick(remote.rc_l[1]);
        select_test(wheels, FRIC_TEST_ENABLED && online, remote.s_r, fric_input == 0.0f);
        if (wheels == test_state::active && (!dji_online(left_fric) || !dji_online(right_fric)))
            wheels = test_state::locked;
        const float fric_torque = wheels == test_state::active ? fric_input * TEST_FRIC_TORQUE_MAX : 0.0f;
        left_fric.update(LEFT_FRIC_DIRECTION * fric_torque * fric_cmd_per_nm);
        right_fric.update(RIGHT_FRIC_DIRECTION * fric_torque * fric_cmd_per_nm);
        vTaskDelayUntil(&wake_time, pdMS_TO_TICKS(1));
    }
}
