//
// Created by klnormal on 12/29/26.
//

#include "gimbal_task.h"
#include "gimbal_ctrl.h"
#include "gimbal_config.h"
#include "bsp/time.h"
#include "planner/tracking_differ.h"
#include "rc/dr16.h"
#include "utils/os.h"
#include "utils/vofa.h"

#include <cmath>
#include <numbers>

[[noreturn]] void gimbal_task(void *) {
    motor::dji yaw("yaw_motor", motor::dji::GM6020, {0x01, YAW_CAN_PORT, motor::dji::CURRENT}, TEST_DJI_TIMEOUT_MS);
    motor::dm pitch("pitch_motor", {.slave_id = PIT_SLAVE_ID, .master_id = PIT_MASTER_ID,
        .port = PIT_CAN_PORT, .mode = motor::dm::MIT, .p_max = 12.5f, .v_max = 30.0f, .t_max = 10.0f});

    auto imu = ins::state();
    // 只试控 Yaw，避免切档时一并使能 Pitch。
    pitch.init();
    pitch.disable();
    Gimbal::gimbal_ctrl gimbal(&imu, &yaw, nullptr);
    gimbal.gimbal_init();
    gimbal.param_set({}, {}, YAW_SMC);

    planner::tracking_differ yaw_td(60.0f, 1.0f, Gimbal::ctrl_freq);
    bool yaw_td_ready = false;
    static_assert(configTICK_RATE_HZ % Gimbal::ctrl_freq == 0);
    constexpr TickType_t period = configTICK_RATE_HZ / Gimbal::ctrl_freq;
    uint8_t cnt = 0;
    for (;;) {
        cnt ++;
        const auto remote = rc::dr16::state();
        imu = ins::state();
        const auto motor = yaw.state();
        const auto now = bsp_time_get_ms();
        const bool remote_valid = remote.timestamp != 0 && now - remote.timestamp <= TEST_RC_TIMEOUT_MS;
        const bool imu_valid = ins::ready() && std::isfinite(imu.yaw) && std::isfinite(imu.gyro[2]) &&
                               std::isfinite(imu.pitch) && std::isfinite(imu.gyro[1]);
        const bool yaw_valid = motor.timestamp != 0 && now - motor.timestamp <= YAW_FEEDBACK_TIMEOUT_MS &&
                               motor.raw.temp < YAW_TEMP_STOP;

        const bool run = remote.s_l == 1 && remote_valid && imu_valid && yaw_valid;
        if (!run) gimbal.gimbal_disable();

        if (!remote_valid || !imu_valid) {
            yaw_td_ready = false;
        } else {
            if (!yaw_td_ready || (run && !yaw.enabled)) {
                yaw_td.clear(imu.yaw);
                yaw_td_ready = true;
            }
            const float raw_target = static_cast<float>(remote.rc_r[0]) / 800.0f * 0.8f * std::numbers::pi_v<float>;
            const auto [target, dot_target] = yaw_td.update_limit(raw_target);
            if (run) {
                gimbal.gimbal_enable();
                gimbal.ctrl_clc(imu.pitch, target, dot_target);
                gimbal.forward_feed();
                gimbal.update();
            }
            if (cnt == 2)
            {
                bsp_uart_printf_async(E_UART_1,"%f,%f,%f,%f,%f,%f\r\n",raw_target, target, dot_target, imu.yaw, imu.gyro[2], gimbal.yaw_torque_);
                cnt = 0;
            }
        }
        os::task::sleep(1);
    }
}
