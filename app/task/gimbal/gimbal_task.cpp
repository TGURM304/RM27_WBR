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


[[noreturn]] void gimbal_task(void *) {
    motor::dji yaw("yaw_motor", motor::dji::GM6020, {0x01, YAW_CAN_PORT, motor::dji::CURRENT}, TEST_DJI_TIMEOUT_MS);
    motor::dm pitch("pitch_motor", {.slave_id = PIT_SLAVE_ID, .master_id = PIT_MASTER_ID,
        .port = PIT_CAN_PORT, .mode = motor::dm::MIT, .p_max = 12.5f, .v_max = 30.0f, .t_max = 10.0f});


    // 切档目标和控制器共用同一帧 INS 数据。
    auto imu = ins::state();
    Gimbal::gimbal_ctrl gimbal(&imu, &yaw, &pitch);
    gimbal.gimbal_init();
    gimbal.param_set({}, {}, YAW_SMC);

    TickType_t wake_time = xTaskGetTickCount();
    for (;;) {
        const auto remote = rc::dr16::state();

        vTaskDelayUntil(&wake_time, 1);
    }
}