//
// Created by klnormal on 12/29/26.
//

#include "gimbal_task.h"
#include "gimbal_ctrl.h"
#include "gimbal_config.h"
#include "bsp/time.h"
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

    float raw_target = 0.0f;
    bool integrating = false;
    static_assert(configTICK_RATE_HZ % Gimbal::ctrl_freq == 0);
    constexpr TickType_t period = configTICK_RATE_HZ / Gimbal::ctrl_freq;
    for (;;) {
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
            integrating = false;
        } else {
            const bool manual = run && remote.s_r == 0;
            if (!run || !yaw.enabled || (manual && !integrating)) {
                raw_target = imu.yaw;
            }
            if (run && remote.s_r != 0) {
                raw_target = remote.s_r * std::numbers::pi_v<float> / 2.0f;
            } else if (manual && integrating && std::abs(remote.rc_r[0]) > TEST_RC_DEADBAND) {
                const float rate = remote.rc_r[0] / 660.0f * YAW_RC_RATE;
                raw_target = std::remainder(raw_target + rate / Gimbal::ctrl_freq, 2.0f * std::numbers::pi_v<float>);
            }
            integrating = manual;
            if (run) {
                gimbal.gimbal_enable();
                gimbal.ctrl_clc(imu.pitch, raw_target);
                gimbal.forward_feed();
                gimbal.update();
            }

            bsp_uart_printf_async(E_UART_1, "%f,%f,0,%f,%f,%f\r\n",
                                  raw_target, raw_target, imu.yaw, imu.gyro[2], gimbal.yaw_torque_);
        }
        os::task::sleep(1);
    }
}
